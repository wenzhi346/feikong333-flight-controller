/**
 * @file CL_ist8310.c
 * @brief v13.0 — ★ 生产版 IST8310 磁力计驱动 ★
 *
 * 基于新项目测试验证通过的代码 (2026-04-28)
 *
 * 硬件配置:
 *   - I2C 总线: i2c1 (PB6=SCL, PB7=SDA)
 *   - 设备地址: 0x0C (7-bit)
 *   - WHO_AM_I: 寄存器 0x00, 值 = 0x10
 *
 * 寄存器映射 (已验证):
 *   0x00: WIA (WHO_AM_I) = 0x10
 *   0x02: STAT1 (状态寄存器, bit0=DRDY)
 *   0x03-04: DATAX_L/H (X轴原始数据)
 *   0x05-06: DATAY_L/H (Y轴原始数据)
 *   0x07-08: DATAZ_L/H (Z轴原始数据)
 *   0x0A: CNTRL1 (控制寄存器, 写0x01启动单次转换)
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>

#include "my_config.h"
#include "CL_ist8310.h"
#include "CL_Vector.h"

/* ================================================================
 * 硬件配置 — 使用 my_config.h 的定义
 * ================================================================ */
#ifndef IST8310_I2C_BUS_NAME
#define IST8310_I2C_BUS_NAME    "i2c1"
#endif

#define IST8310_ADDR            0x0C    /* 7位I2C地址 */

/* ================================================================
 * IST8310 寄存器地址定义
 * ================================================================ */
#define IST8310_REG_WIA         0x00    /* WHO_AM_I, 读出应为 0x10 */
#define IST8310_REG_STAT1       0x02    /* 状态寄存器1, bit0=DRDY */
#define IST8310_REG_DATAX       0x03    /* X轴数据低字节 */
#define IST8310_REG_DATAY       0x05    /* Y轴数据低字节 */
#define IST8310_REG_DATAZ       0x07    /* Z轴数据低字节 */
#define IST8310_REG_CNTRL1      0x0A    /* 控制寄存器1 */




/* ================================================================
 * 调试开关
 * ================================================================ */
#define MAG_DEBUG    0
#if MAG_DEBUG
#define LOG(fmt, ...)   rt_kprintf("[MAG] " fmt, ##__VA_ARGS__)
#define LOG_E(fmt, ...) rt_kprintf("[MAG][ERROR] " fmt, ##__VA_ARGS__)
#define LOG_W(fmt, ...) rt_kprintf("[MAG][WARN]  " fmt, ##__VA_ARGS__)
#else
#define LOG(...)
#define LOG_E(...)
#define LOG_W(...)
#endif


/* ================================================================
 * 内部状态
 * ================================================================ */
static struct rt_i2c_bus_device *mag_bus = RT_NULL;


extern rt_uint8_t Mag_Health;   /* ← 新增：引用 main.c 中的定义 */

magnetometer_t mag = { .healthy = 0 };

/* ===== 硬磁校准数据 ===== */
#define MAG_CALIB_SAMPLES   100         /* 采集100个样本 */
static int16_t calib_min[3] = {0, 0, 0};
static int16_t calib_max[3] = {0, 0, 0};
static int16_t calib_bias[3] = {0, 0, 0};
static int32_t calib_sum[3] = {0, 0, 0};     /* ★ 累加和，用于静态平均法 ★ */
static uint16_t calib_count = 0;
static bool    calib_done = false;

/**
 * @brief 磁力计自动校准
 *
 * 策略：
 *   采集 MAG_CALIB_SAMPLES 个样本
 *   → 如果有移动（范围>50counts）：用 (max+min)/2 算偏移（准确）
 *   → 如果没移动：用平均值当偏移（够用，防止AHRS发散）
 */
static void mag_calib_collect(int16_t x, int16_t y, int16_t z)
{
    if (calib_done) return;

    if (calib_count == 0) {
        calib_min[0] = calib_max[0] = x;
        calib_min[1] = calib_max[1] = y;
        calib_min[2] = calib_max[2] = z;
        calib_sum[0] = x; calib_sum[1] = y; calib_sum[2] = z;
    } else {
        if (x < calib_min[0]) calib_min[0] = x;
        if (x > calib_max[0]) calib_max[0] = x;
        if (y < calib_min[1]) calib_min[1] = y;
        if (y > calib_max[1]) calib_max[1] = y;
        if (z < calib_min[2]) calib_min[2] = z;
        if (z > calib_max[2]) calib_max[2] = z;
        calib_sum[0] += x; calib_sum[1] += y; calib_sum[2] += z;
    }
    calib_count++;

    if (calib_count >= MAG_CALIB_SAMPLES) {
        int16_t range_x = calib_max[0] - calib_min[0];
        int16_t range_y = calib_max[1] - calib_min[1];
        int16_t range_z = calib_max[2] - calib_min[2];

        if (range_x > 50 || range_y > 50 || range_z > 50) {
            /* 有移动 → 用 (max+min)/2 算偏移（准确） */
            calib_bias[0] = (calib_max[0] + calib_min[0]) / 2;
            calib_bias[1] = (calib_max[1] + calib_min[1]) / 2;
            calib_bias[2] = (calib_max[2] + calib_min[2]) / 2;
            rt_kprintf("★★★ MAG CALIB (min/max) bias=(%d,%d,%d) cnt=%d ★★★\n",
                calib_bias[0], calib_bias[1], calib_bias[2], calib_count);
        } else {
            /* 没移动 → 用平均值当偏移（够用） */
            calib_bias[0] = (int16_t)(calib_sum[0] / calib_count);
            calib_bias[1] = (int16_t)(calib_sum[1] / calib_count);
            calib_bias[2] = (int16_t)(calib_sum[2] / calib_count);
            rt_kprintf("★★★ MAG CALIB (average) bias=(%d,%d,%d) cnt=%d ★★★\n",
                calib_bias[0], calib_bias[1], calib_bias[2], calib_count);
        }
        calib_done = true;
    }
}





/* ================================================================
 * I2C 基础操作函数
 * ================================================================ */

/**
 * 读取单个或多个连续寄存器
 */
static rt_err_t ist8310_read_regs(rt_uint8_t reg, rt_uint8_t len, rt_uint8_t *buf)
{
    struct rt_i2c_msg msgs[2];

    msgs[0].addr = IST8310_ADDR;
    msgs[0].flags = RT_I2C_WR;
    msgs[0].buf = &reg;
    msgs[0].len = 1;

    msgs[1].addr = IST8310_ADDR;
    msgs[1].flags = RT_I2C_RD;
    msgs[1].buf = buf;
    msgs[1].len = len;

    if (rt_i2c_transfer(mag_bus, msgs, 2) == 2) {
        return RT_EOK;
    }

    return -RT_ERROR;
}

/**
 * 写入单个寄存器
 */
static rt_err_t ist8310_write_reg(rt_uint8_t reg, rt_uint8_t data)
{
    rt_uint8_t buf[2];
    struct rt_i2c_msg msg;

    buf[0] = reg;
    buf[1] = data;

    msg.addr = IST8310_ADDR;
    msg.flags = RT_I2C_WR;
    msg.buf = buf;
    msg.len = 2;

    if (rt_i2c_transfer(mag_bus, &msg, 1) == 1) {
        return RT_EOK;
    }

    return -RT_ERROR;
}

/**
 * 读取16位有符号值 (小端序: LSB first)
 */
static int16_t read_16_le(rt_uint8_t low_addr, rt_uint8_t high_addr)
{
    rt_uint8_t buf[2];

    if (ist8310_read_regs(low_addr, 2, buf) != RT_EOK) {
        return 0;
    }

    return (int16_t)((buf[1] << 8) | buf[0]);
}

/* ================================================================
 * 初始化函数 — 对外接口 ist8310_init()
 * ================================================================ */
rt_err_t ist8310_init(void)
{
    rt_uint8_t wia_val = 0;

    LOG("╔════════════════════════════════════╗\n");
    LOG("║  IST8310 Driver v13.0 (生产版)     ║\n");
    LOG("╚════════════════════════════════════╝\n\n");

    /* ===== Step 1: 查找I2C总线设备 ===== */
    mag_bus = rt_i2c_bus_device_find(IST8310_I2C_BUS_NAME);
    if (mag_bus == RT_NULL) {
        LOG_E("[ERROR] Can't find I2C bus '%s'!\n", IST8310_I2C_BUS_NAME);
        return RT_ERROR;
    }

    LOG("I2C Bus: %s, Addr: 0x%02X\n", IST8310_I2C_BUS_NAME, IST8310_ADDR);

    /* 等待传感器上电稳定 */
    rt_thread_mdelay(100);

    /* ===== Step 2: 验证WHO_AM_I ===== */
    if (ist8310_read_regs(IST8310_REG_WIA, 1, &wia_val) != RT_EOK) {
        LOG_E("[ERROR] Failed to read WHO_AM_I!\n");
        return RT_ERROR;
    }

    LOG("WHO_AM_I [0x%02X] = 0x%02X (expected: 0x10)\n",
        IST8310_REG_WIA, wia_val);

    if (wia_val != 0x10) {
        LOG_E("[ERROR] WHO_AM_I mismatch! Got 0x%02X, expected 0x10\n", wia_val);
        LOG_E("  This may not be a standard IST8310 chip.\n");
        return RT_ERROR;
    }

    LOG("★ IST8310 chip ID verified!\n");

    /* ===== Step 3: 配置控制寄存器 (可选) ===== */
    /* CNTRL1: 单次转换模式, 后续每次读取时触发 */
    if (ist8310_write_reg(IST8310_REG_CNTRL1, 0x01) != RT_EOK) {
        LOG_W("[WARN] Failed to write CNTRL1 register!\n");
    } else {
        LOG("Control register configured OK.\n");
    }

    /* 等待第一次测量完成 */
    rt_thread_mdelay(10);

    /* ===== Step 4: 初始读取验证 ===== */
    Vector3i16 raw_test;
    if (ist8310_get_magn_raw(&raw_test) == RT_EOK) {
        LOG("Initial reading: X=%6d, Y=%6d, Z=%6d\n",
            raw_test.x, raw_test.y, raw_test.z);

        /* 标记为健康 */
        mag.healthy = 1;
        Mag_Health = 1;

        LOG("★★★ IST8310 Init SUCCESS! ★★★\n\n");
        return RT_EOK;
    } else {
        LOG_W("[WARN] Initial read failed, but init continues...\n");
        mag.healthy = 1;  /* 仍然标记健康，后续读取可能恢复 */
        Mag_Health = 1;
        return RT_EOK;
    }
}

/* ================================================================
 * 读取原始数据 — 对外接口 ist8310_get_magn_raw()
 * ================================================================ */
int ist8310_get_magn_raw(Vector3i16 *raw_magn)
{
    rt_uint8_t buf[6];
    rt_uint8_t status;

    if (!mag_bus || !raw_magn) {
        return -RT_ERROR;
    }

    /* ===== 启动单次测量 ===== */
    if (ist8310_write_reg(IST8310_REG_CNTRL1, 0x01) != RT_EOK) {
        return -RT_ERROR;
    }

    /* 等待测量完成 (约5ms典型值, 给10ms余量) */
    rt_thread_mdelay(6);

    /* ===== 检查数据就绪标志 ===== */
    if (ist8310_read_regs(IST8310_REG_STAT1, 1, &status) != RT_EOK) {
        return -RT_ERROR;
    }

    if (!(status & 0x01)) {
        /* 数据未就绪 */
        return -RT_ERROR;
    }

    /* ===== 读取XYZ三轴数据 (6字节) ===== */
    if (ist8310_read_regs(IST8310_REG_DATAX, 6, buf) != RT_EOK) {
        return -RT_ERROR;
    }

    /* 组合为16位有符号整数 (LSB first / 小端序) */
    raw_magn->x = (int16_t)((buf[1] << 8) | buf[0]);
    raw_magn->y = (int16_t)((buf[3] << 8) | buf[2]);
    raw_magn->z = (int16_t)((buf[5] << 8) | buf[4]);

    /* ★ 采集校准样本 ★ */
    mag_calib_collect(raw_magn->x, raw_magn->y, raw_magn->z);

    /* 同时更新全局结构体的原始数据 */
    mag.raw.x = raw_magn->x;
    mag.raw.y = raw_magn->y;
    mag.raw.z = raw_magn->z;

    return RT_EOK;
}

/* ================================================================
 * 读取校准后的数据 (uT单位) — 对外接口 ist8310_get_magn()
 * ================================================================ */
int ist8310_get_magn(Vector3f *magn)
{
    Vector3i16 raw;

    if (ist8310_get_magn_raw(&raw) != RT_EOK) {
        return -RT_ERROR;
    }

    /* ★ 减去硬磁偏移（充电宝等产生的固定磁场）★ */
    int16_t corrected[3];
    if (calib_done) {
        corrected[0] = raw.x - calib_bias[0];
        corrected[1] = raw.y - calib_bias[1];
        corrected[2] = raw.z - calib_bias[2];
    } else {
        corrected[0] = raw.x;
        corrected[1] = raw.y;
        corrected[2] = raw.z;
    }

    /*
     * IST8310 灵敏度系数:
     *   简化处理: 使用统一灵敏度 0.15 uT/LSB
     */
    const float SENSITIVITY = 0.15f;  /* uT per LSB */

    magn->x = (float)corrected[0] * SENSITIVITY;
    magn->y = (float)corrected[1] * SENSITIVITY;
    magn->z = (float)corrected[2] * SENSITIVITY;

    /* 更新全局结构体 */
    mag.magn.x = magn->x;
    mag.magn.y = magn->y;
    mag.magn.z = magn->z;

    return RT_EOK;
}

/* ================================================================
 * 数据读取接口 — 被主循环调用 (float 数组格式)
 * ================================================================ */
rt_err_t ist8310_read_mag(float *mag_data)
{
    static int cnt = 0;
    cnt++;

    if (!mag_bus || !mag_data) {
        return RT_ERROR;
    }

    /* 使用 get_magn 接口读取并转换单位 */
    Vector3f magn;
    if (ist8310_get_magn(&magn) != RT_EOK) {
        Mag_Health = 0;
        return RT_ERROR;
    }

    /* 输出到调用方数组 */
    mag_data[0] = magn.x;
    mag_data[1] = magn.y;
    mag_data[2] = magn.z;

    Mag_Health = 1;

    /* 调试输出 (每20次打印一次详情) */
#if MAG_DEBUG
    if ((cnt % 20) == 1) {
        LOG("MAG[%d]: raw=(%5d,%5d,%5d) uT=(%.1f,%.1f,%.1f)\n",
            cnt, mag.raw.x, mag.raw.y, mag.raw.z,
            mag.magn.x, mag.magn.y, mag.magn.z);
    }
#endif

    return RT_EOK;
}
