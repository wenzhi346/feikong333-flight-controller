/**
 * @file imu_adapter.c
 * @brief ICM20608传感器适配层实现
 */
#include "imu_adapter.h"
#include "icm20608.h"
#include "my_config.h"

#define DBG_TAG "imu.adapter"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* ===== 内部状态 ===== */
static icm20608_device_t icm_dev = RT_NULL;
static bool calibrated = false;

/* 标定偏移值 */
static int16_t gyro_offset[3] = {0, 0, 0};   /* ← 修正：用逗号不是空格 */
static int16_t acce_offset[3] = {0, 0, 0};


/* 浮点打印辅助函数 (rt_kprintf不支持%f - 未使用，保留供调试) */
//static void print_float(const char *name, float val)
//{
//    int int_part = (int)val;
//    int frac_part = abs((int)(val * 100)) % 100;
//    rt_kprintf("%s=%d.%02d", name, int_part, frac_part);
//}

//static void print_imu_data(float gx, float gy, float gz, float ax, float ay, float az)
//{
//    rt_kprintf("[IMU] phys: ");
//    print_float("gx", gx);
//    print_float(" gy", gy);
//    print_float(" gz", gz);
//    rt_kprintf(" | ");
//    print_float("ax", ax);
//    print_float(" ay", ay);
//    print_float(" az", az);
//    rt_kprintf("\n");
//}



/* ===== 实现 ===== */

int imu_adapter_init(void)
{
    icm_dev = icm20608_init(ICM_I2C_BUS_NAME);
    if (icm_dev == RT_NULL) {
        LOG_E("ICM20608 init failed! Check I2C bus '%s'", ICM_I2C_BUS_NAME);
        return RT_ERROR;
    }
    LOG_I("ICM20608 init OK on %s (default: gyro±250dps, accel±2g)", ICM_I2C_BUS_NAME);
    return RT_EOK;
}

int imu_calibrate(int samples)
{
    if (icm_dev == RT_NULL) return RT_ERROR;

    long sum_gyro[3] = {0, 0, 0};
    long sum_acce[3] = {0, 0, 0};

    LOG_I("Calibrating ICM20608 (%d samples)...", samples);
    LOG_I("Keep the drone still and level!");

    for (int i = 0; i < samples; i++) {
        int16_t gx, gy, gz, ax, ay, az;

        if (icm20608_get_gyro(icm_dev, &gx, &gy, &gz) != RT_EOK ||
            icm20608_get_accel(icm_dev, &ax, &ay, &az) != RT_EOK)
        {
            rt_thread_mdelay(2);
            i--;
            continue;
        }

        sum_gyro[0] += gx; sum_gyro[1] += gy; sum_gyro[2] += gz;
        sum_acce[0] += ax; sum_acce[1] += ay; sum_acce[2] += az;

        rt_thread_mdelay(2);

//        if (i % 100 == 99) {
//            LOG_D("  Calibrating... %d/%d", i+1, samples);
//        }
    }

    /* 计算平均值 */
    gyro_offset[0] = (int16_t)(sum_gyro[0] / samples);
    gyro_offset[1] = (int16_t)(sum_gyro[1] / samples);
    gyro_offset[2] = (int16_t)(sum_gyro[2] / samples);

    acce_offset[0] = (int16_t)(sum_acce[0] / samples);
    acce_offset[1] = (int16_t)(sum_acce[1] / samples);
    acce_offset[2] = (int16_t)(sum_acce[2] / samples - 16384);  /* ★ 减去1g ★ */

    /* ↑ 注意：acce_offset[2] ≈ 16384 (1g @ ±2g range) */

    LOG_I("Calibration DONE!");
    LOG_I("  Gyro offset: [%6d, %6d, %6d]",
           gyro_offset[0], gyro_offset[1], gyro_offset[2]);
    LOG_I("  Acce offset: [%6d, %6d, %6d]",
           acce_offset[0], acce_offset[1], acce_offset[2]);
    /* 如果 acce_offset[2] ≈ 16384，说明标定正确 */

    calibrated = true;
    return RT_EOK;
}

int imu_read(Vector3f *gyro, Vector3f *acce)
{
    int16_t raw_gx, raw_gy, raw_gz;
    int16_t raw_ax, raw_ay, raw_az;

    if (icm_dev == RT_NULL) return RT_ERROR;

    if (icm20608_get_gyro(icm_dev, &raw_gx, &raw_gy, &raw_gz) != RT_EOK)
        return RT_ERROR;
    if (icm20608_get_accel(icm_dev, &raw_ax, &raw_ay, &raw_az) != RT_EOK)
        return RT_ERROR;

    /* ★ X/Y轴交换：ICM20608的X轴对应机体俯仰，Y轴对应横滚 ★ */
    gyro->x = (float)(raw_gy - gyro_offset[1]) / 131.0f;
    gyro->y = (float)(raw_gx - gyro_offset[0]) / 131.0f;
    gyro->z = (float)(raw_gz - gyro_offset[2]) / 131.0f;

    acce->x = (float)(raw_ay - acce_offset[1]) / 16384.0f;
    acce->y = (float)(raw_ax - acce_offset[0]) / 16384.0f;
    acce->z = (float)(raw_az - acce_offset[2]) / 16384.0f;

    /* AHRS内部已有5点滑动平均滤波，此处不再额外滤波 */

    /* ★ 绝对不要减重力！AHRS 需要用重力向量来修正姿态 ★ */
    /* acce->z -= 1.0f;  ← 删除这行！ */



    return RT_EOK;
}

bool imu_is_calibrated(void)
{
    return calibrated;
}
