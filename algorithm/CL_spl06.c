/*
 * SPL06 气压计驱动 - GPIO软件SPI版本 (bit-bang) v2
 *
 * 不依赖 RT-Thread spi设备模型，直接用rt_pin_xxx操作GPIO模拟SPI时序
 * 接线: SCK=PF7, MOSI=PF5, MISO=PF6, CS=PF15, VCC=3.3V, GND=GND
 *
 * v2: 修复SPI Mode 3时序，增加调试信息
 */

#include "CL_spl06.h"
#include <rtthread.h>
#include <math.h>

/* ==================== GPIO引脚定义 ==================== */
#define SPL06_SCK     GET_PIN(F, 7)     /* PF7 → 时钟 */
#define SPL06_MOSI    GET_PIN(F, 5)     /* PF5 → 主机出 */
#define SPL06_MISO    GET_PIN(F, 6)     /* PF6 → 主机入 */
#define SPL06_CS      GET_PIN(F, 15)    /* PF15→ 片选 */

/* SPI延时 (168MHz下约50ns~100ns，可根据需要调整) */
#define SPI_DELAY()    { volatile int _d = 10; while(_d-- > 0); }

/* 调试开关: 1=打印详细信息, 0=静默 */
#define SPL06_DEBUG    0

#if SPL06_DEBUG
    #define SPL06_LOG(...)   rt_kprintf(__VA_ARGS__)
#else
    #define SPL06_LOG(...)
#endif

/* ==================== 全局变量 ==================== */

altimeter_t alt = {
    .baro          = {0.0f, 0.0f, 0.0f},
    .temperature   = 0.0f,
    .altitude      = 0.0f,
    .baro_healthy  = {false, false, false},
};

static struct spl0601_t spl0601;
static struct spl0601_t *p_spl0601;

static bool spl06_inited = false;


static uint32_t last_t = 0;

/* ==================== 底层GPIO SPI模拟 ==================== */

/*
 * ★ SPI Mode 3 (CPOL=1, CPHA=1) 正确时序 ★
 *
 *      ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾
 * SCK        ‾\_____/‾\_____/‾\_____/‾\_____
 *                  ↓     ↓     ↓     ↓
 * MOSI    ====X=====X=====X=====X=====
 *            [D7]  [D6]  [D5]  ... [D0]
 *                        ↑     ↑     ↑
 * MISO    ????????R??????R??????R??????R
 *
 * - 空闲态: SCK = HIGH
 * - 第1步: SCK 拉低 (下降沿)
 * - 第2步: 设置 MOSI 数据
 * - 第3步: 延时等待稳定
 * - 第4步: SCK 拉高 (上升沿) → 从机在下降沿采样MOSI
 * - 第5步: 读取 MISO (SCK高电平期间数据有效)
 * - 第6步: 延时
 */

static void spl06_gpio_init(void)
{
    rt_pin_mode(SPL06_CS,   PIN_MODE_OUTPUT);
    rt_pin_mode(SPL06_SCK,  PIN_MODE_OUTPUT);
    rt_pin_mode(SPL06_MOSI, PIN_MODE_OUTPUT);
    rt_pin_mode(SPL06_MISO, PIN_MODE_INPUT_PULLUP);  /* ★ 改用上拉输入! */

    /* 初始状态: CS高(不选中), SCK高(Mode3空闲态), MOSI高 */
    rt_pin_write(SPL06_CS,   PIN_HIGH);
    rt_pin_write(SPL06_SCK,  PIN_HIGH);
    rt_pin_write(SPL06_MOSI, PIN_HIGH);

    rt_thread_mdelay(10);

    SPL06_LOG("[SPL06] GPIO init OK (SCK=PF7, MOSI=PF5, MISO=PF6, CS=PF15)\n");
}

static uint8_t spl06_spi_transfer(uint8_t tx_byte)
{
    uint8_t rx_byte = 0;
    int i;

    for (i = 7; i >= 0; i--)
    {
        /* Step 1: 拉低SCK (产生下降沿) */
        rt_pin_write(SPL06_SCK, PIN_LOW);
        SPI_DELAY();

        /* Step 2: 设置MOSI数据 (在SCK低电平期间放好数据) */
        if (tx_byte & (1 << i))
            rt_pin_write(SPL06_MOSI, PIN_HIGH);
        else
            rt_pin_write(SPL06_MOSI, PIN_LOW);

        SPI_DELAY();  /* 让MOSI数据稳定 */

        /* Step 3: 拉高SCK (产生上升沿) → 从机在下降沿采样MOSI */
        rt_pin_write(SPL06_SCK, PIN_HIGH);
        SPI_DELAY();  /* 从机在上升沿后输出MISO数据 */

        /* Step 4: 读取MISO (在SCK高电平期间读取) */
        if (rt_pin_read(SPL06_MISO))
            rx_byte |= (1 << i);

        SPI_DELAY();
    }

    return rx_byte;
}

/* 读一个寄存器 */
uint8_t spl06_reg_read(uint8_t addr)
{
    uint8_t data;

    rt_pin_write(SPL06_CS, PIN_LOW);       /* CS拉低 */
    SPI_DELAY(); SPI_DELAY();

    spl06_spi_transfer(addr | 0x80);        /* 写地址(读命令) */
    data = spl06_spi_transfer(0xFF);        /* 读数据 */

    SPI_DELAY(); SPI_DELAY();
    rt_pin_write(SPL06_CS, PIN_HIGH);       /* CS释放 */

    return data;
}

/* 连续读N个寄存器 */
void spl06_reg_read_nbyte(uint8_t addr, uint8_t *buf, uint32_t len)
{
    uint32_t i;

    rt_pin_write(SPL06_CS, PIN_LOW);
    SPI_DELAY(); SPI_DELAY();

    spl06_spi_transfer(addr | 0x80);        /* 写地址(读命令) */

    for (i = 0; i < len; i++)
    {
        buf[i] = spl06_spi_transfer(0xFF);
    }

    SPI_DELAY(); SPI_DELAY();
    rt_pin_write(SPL06_CS, PIN_HIGH);
}

/* 写一个寄存器 */
void spl06_reg_write(uint8_t addr, uint8_t value)
{
    rt_pin_write(SPL06_CS, PIN_LOW);
    SPI_DELAY(); SPI_DELAY();

    spl06_spi_transfer(addr);              /* 写地址(写命令) */
    spl06_spi_transfer(value);             /* 写数据 */

    SPI_DELAY(); SPI_DELAY();
    rt_pin_write(SPL06_CS, PIN_HIGH);
}

/* ==================== 初始化函数 ==================== */

int spl06_attach(const char *dev_name)
{
    spl06_gpio_init();
    return RT_EOK;
}

int spl06_init(void)
{
    p_spl0601 = &spl0601;
    p_spl0601->i32rawPressure    = 0;
    p_spl0601->i32rawTemperature = 0;

    if (!spl06_inited)
    {
        spl06_gpio_init();

        /* ★ MISO线路测试: 不接芯片时MISO应该被上拉为HIGH */
        rt_pin_write(SPL06_CS, PIN_HIGH);  /* 确保CS高(不选中芯片) */
        int miso_test = rt_pin_read(SPL06_MISO);
        SPL06_LOG("[SPL06] MISO line test (CS HIGH): %s\n",
                   miso_test ? "HIGH (OK/正常)" : "LOW (!!!异常!!!)");
        if (miso_test == 0)
        {
            SPL06_LOG("[SPL06] !!! MISO被拉低 - 检查接线或模块供电 !!!\n");
        }

        rt_thread_mdelay(10);
    }

    /* 读取 Chip ID 寄存器 (SPL06-001应该是0x10) */
    p_spl0601->chip_id = spl06_reg_read(0x0D);
    SPL06_LOG("[SPL06] Read CHIP_ID(0x0D) = 0x%02X (expect 0x10)\n",
              p_spl0601->chip_id);

    if (p_spl0601->chip_id != 0x10)
    {
        /* 尝试多次读取 */
        int retry;
        for (retry = 0; retry < 3; retry++)
        {
            rt_thread_mdelay(50);
            p_spl0601->chip_id = spl06_reg_read(0x0D);
            SPL06_LOG("[SPL06] Retry %d: CHIP_ID = 0x%02X\n",
                      retry+1, p_spl0601->chip_id);
            if (p_spl0601->chip_id == 0x10) break;
        }
    }

    if (p_spl0601->chip_id != 0x10)
    {
        SPL06_LOG("[SPL06] !!! INIT FAILED - Chip ID mismatch !!!\n");
        SPL06_LOG("[SPL06] Check wiring:\n");
        SPL06_LOG("[SPL06]   VCC -> 3.3V\n");
        SPL06_LOG("[SPL06]   GND -> GND\n");
        SPL06_LOG("[SPL06]   SCK -> PF7\n");
        SPL06_LOG("[SPL06]   SDI/MOSI -> PF5\n");
        SPL06_LOG("[SPL06]   SDO/MISO -> PF6\n");
        SPL06_LOG("[SPL06]   CS/CSB -> PF15\n");
        return RT_ERROR;
    }

    /* Chip ID正确，继续初始化 */
    rt_thread_mdelay(10);

    spl0601_get_calib_param();
    SPL06_LOG("[SPL06] Calibration params loaded\n");

    spl0601_rateset(PRESSURE_SENSOR, 128, 16);
    spl0601_rateset(TEMPERATURE_SENSOR, 8, 8);
    spl0601_start_continuous(CONTINUOUS_P_AND_T);

    alt.baro_healthy[0] = true;
    spl06_inited = true;

        last_t = rt_tick_get();

    SPL06_LOG("[SPL06] Init SUCCESS - continuous P+T mode started\n");
    return RT_EOK;
}

/* ==================== 采样率设置 ==================== */

void spl0601_rateset(uint8_t iSensor, uint8_t u8SmplRate, uint8_t u8OverSmpl)
{
    uint8_t reg = 0;
    int32_t i32kPkT = 0;
    switch (u8SmplRate) {
        case 2:    reg |= (1 << 4); break;
        case 4:    reg |= (2 << 4); break;
        case 8:    reg |= (3 << 4); break;
        case 16:   reg |= (4 << 4); break;
        case 32:   reg |= (5 << 4); break;
        case 64:   reg |= (6 << 4); break;
        case 128:  reg |= (7 << 4); break;
        case 1:
        default:   break;
    }
    switch (u8OverSmpl) {
        case 2:    reg |= 1;   i32kPkT = 1572864; break;
        case 4:    reg |= 2;   i32kPkT = 3670016; break;
        case 8:    reg |= 3;   i32kPkT = 7864320; break;
        case 16:   i32kPkT = 253952;    reg |= 4; break;
        case 32:   i32kPkT = 516096;    reg |= 5; break;
        case 64:   i32kPkT = 1040384;   reg |= 6; break;
        case 128:  i32kPkT = 2088960;   reg |= 7; break;
        case 1:
        default:   i32kPkT = 524288;    break;
    }

    if (iSensor == 0) {
        p_spl0601->i32kP = i32kPkT;
        spl06_reg_write(0x06, reg);
        if (u8OverSmpl > 8) {
            reg = spl06_reg_read(0x09);
            spl06_reg_write(0x09, reg | 0x04);
        }
    }
    if (iSensor == 1) {
        p_spl0601->i32kT = i32kPkT;
        spl06_reg_write(0x07, reg | 0x80);
        if (u8OverSmpl > 8) {
            reg = spl06_reg_read(0x09);
            spl06_reg_write(0x09, reg | 0x08);
        }
    }
}

/* ==================== 获取校准参数 ==================== */

void spl0601_get_calib_param(void)
{
    uint32_t h, m, l;
    h = spl06_reg_read(0x10);  l = spl06_reg_read(0x11);
    p_spl0601->calib_param.c0 = (int16_t)(h << 4 | l >> 4);
    p_spl0601->calib_param.c0 = (p_spl0601->calib_param.c0 & 0x0800) ?
                                  (0xF000 | p_spl0601->calib_param.c0) : p_spl0601->calib_param.c0;
    h = spl06_reg_read(0x11);  l = spl06_reg_read(0x12);
    p_spl0601->calib_param.c1 = (int16_t)((h & 0x0F) << 8 | l);
    p_spl0601->calib_param.c1 = (p_spl0601->calib_param.c1 & 0x0800) ?
                                  (0xF000 | p_spl0601->calib_param.c1) : p_spl0601->calib_param.c1;
    h = spl06_reg_read(0x13);  m = spl06_reg_read(0x14);  l = spl06_reg_read(0x15);
    p_spl0601->calib_param.c00 = (int32_t)(h << 12 | (int32_t)m << 4 | (int32_t)l >> 4);
    p_spl0601->calib_param.c00 = (p_spl0601->calib_param.c00 & 0x080000) ?
                                   (0xFFF00000 | p_spl0601->calib_param.c00) : p_spl0601->calib_param.c00;
    h = spl06_reg_read(0x15);  m = spl06_reg_read(0x16);  l = spl06_reg_read(0x17);
    p_spl0601->calib_param.c10 = (int32_t)(h << 16 | (int32_t)m << 8 | l);
    p_spl0601->calib_param.c10 = (p_spl0601->calib_param.c10 & 0x080000) ?
                                   (0xFFF00000 | p_spl0601->calib_param.c10) : p_spl0601->calib_param.c10;
    h = spl06_reg_read(0x18);  l = spl06_reg_read(0x19);
    p_spl0601->calib_param.c01 = (int16_t)(h << 8 | l);
    h = spl06_reg_read(0x1A);  l = spl06_reg_read(0x1B);
    p_spl0601->calib_param.c11 = (int16_t)(h << 8 | l);
    h = spl06_reg_read(0x1C);  l = spl06_reg_read(0x1D);
    p_spl0601->calib_param.c20 = (int16_t)(h << 8 | l);
    h = spl06_reg_read(0x1E);  l = spl06_reg_read(0x1F);
    p_spl0601->calib_param.c21 = (int16_t)(h << 8 | l);
    h = spl06_reg_read(0x20);  l = spl06_reg_read(0x21);
    p_spl0601->calib_param.c30 = (int16_t)(h << 8 | l);
}

/* ==================== 发起测量命令 ==================== */

void spl0601_start_temperature(void)
{
    spl06_reg_write(0x08, 0x02);
}

void spl0601_start_pressure(void)
{
    spl06_reg_write(0x08, 0x01);
}

void spl0601_start_continuous(uint8_t mode)
{
    spl06_reg_write(0x08, mode + 4);
}

/* ==================== 获取原始值 ==================== */

void spl0601_get_raw_temp(void)
{
    uint8_t h[3] = {0};
    spl06_reg_read_nbyte(0x03, h, 3);
    p_spl0601->i32rawTemperature = (int32_t)h[0] << 16 | (int32_t)h[1] << 8 | (int32_t)h[2];
    p_spl0601->i32rawTemperature = (p_spl0601->i32rawTemperature & 0x800000) ?
                                     (0xFF000000 | p_spl0601->i32rawTemperature) : p_spl0601->i32rawTemperature;
}

void spl0601_get_raw_pressure(void)
{
    uint8_t h[3];
    spl06_reg_read_nbyte(0x00, h, 3);
    p_spl0601->i32rawPressure = (int32_t)h[0] << 16 | (int32_t)h[1] << 8 | (int32_t)h[2];
    p_spl0601->i32rawPressure = (p_spl0601->i32rawPressure & 0x800000) ?
                                  (0xFF000000 | p_spl0601->i32rawPressure) : p_spl0601->i32rawPressure;
}

/* ==================== 获取物理量 ==================== */

float spl0601_get_temperature(void)
{
    float fTsc, fTCompensate;

    if (!spl06_inited) return 0.0f;

    spl0601_get_raw_temp();
    fTsc = p_spl0601->i32rawTemperature / (float)p_spl0601->i32kT;
    fTCompensate = p_spl0601->calib_param.c0 * 0.5f + p_spl0601->calib_param.c1 * fTsc;
    return fTCompensate;
}

float spl0601_get_pressure(void)
{
    float fTsc, fPsc, qua2, qua3, fPCompensate;

    if (!spl06_inited) return 0.0f;

    spl0601_get_raw_pressure();
    fTsc = p_spl0601->i32rawTemperature / (float)p_spl0601->i32kT;
    fPsc = p_spl0601->i32rawPressure / (float)p_spl0601->i32kP;
    qua2 = p_spl0601->calib_param.c10 + fPsc * (p_spl0601->calib_param.c20 + fPsc * p_spl0601->calib_param.c30);
    qua3 = fTsc * fPsc * (p_spl0601->calib_param.c11 + fPsc * p_spl0601->calib_param.c21);
    fPCompensate = p_spl0601->calib_param.c00 + fPsc * qua2 + fTsc * p_spl0601->calib_param.c01 + qua3;
    return fPCompensate / 100.0f;   /* ★ Pa → hPa */

}

/* ==================== ★ 一站式更新函数 ==================== */
static float ground_alt_offset = -1.0f;      /* ★ 地面高度偏移，首次读数为0 ★ */

void spl06_update(void)
{
    if (!spl06_inited || !alt.baro_healthy[0]) return;

    alt.temperature = spl0601_get_temperature();
    alt.baro[0]     = spl0601_get_pressure();

    if (alt.baro[0] < 300.0f || alt.baro[0] > 1200.0f) {
           /* 气压值超出合理范围 (300~1200 hPa) */
           alt.baro_healthy[0] = false;
           return;
       }

       alt.baro_healthy[0] = true;

    /* 国际标准大气公式 - 得到绝对海拔高度 */
    float pressure_ratio = alt.baro[0] / 1013.25f;
    float abs_altitude = 44330.0f * (1.0f - powf(pressure_ratio, 1.0f / 5.255f));

    /* ★ 首次读数：记录地面高度作为偏移量 ★ */
    if (ground_alt_offset < -0.1f) {
        ground_alt_offset = abs_altitude;
        spl06_reset_altitude();
    }

    alt.altitude = abs_altitude - ground_alt_offset;  /* 相对高度（地面=0） */


    uint32_t now = rt_tick_get();
    float dt = (now - last_t) / 1000.0f;  /* 转换为秒 */
    if (dt > 0.001f) {
        spl06_estimate_altitude(dt);
        last_t = now;
    }
}

/* ==================== 高度估计 (新增) ==================== */
static float filtered_alt = 0.0f;          /* 滤波后高度 */
static float vertical_vel = 0.0f;          /* 垂直速度 */
static float last_alt = 0.0f;             /* 上次高度 */
static uint32_t last_tick = 0;            /* 上次更新时间 */

void spl06_estimate_altitude(float dt)
{
    if (!spl06_inited || !alt.baro_healthy[0]) return;

    /* 读取原始高度 */
    float raw_alt = alt.altitude;

    /* 低通滤波 */
    filtered_alt = ALT_COMP_FILTER_K * filtered_alt + (1.0f - ALT_COMP_FILTER_K) * raw_alt;

    /* 计算垂直速度 (高度微分 + 加速度积分) */
    float alt_vel = (filtered_alt - last_alt) / dt;

    /* TODO: 融合加速度计Z轴数据 */
    /* vertical_vel = VEL_COMP_FILTER_K * vertical_vel + (1.0f - VEL_COMP_FILTER_K) * alt_vel; */

    vertical_vel = alt_vel;  /* 暂不使用加速度计 */
    last_alt = filtered_alt;
}

float spl06_get_filtered_altitude(void)
{
    return filtered_alt;
}

float spl06_get_vertical_velocity(void)
{
    return vertical_vel;
}

void spl06_reset_altitude(void)
{
    filtered_alt = alt.altitude;
    vertical_vel = 0.0f;
    last_alt = filtered_alt;
    last_tick = rt_tick_get();
}

