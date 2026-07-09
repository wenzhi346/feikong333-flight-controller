/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2022-03-28     CGY       the first version
 * 2026-04-19     修复      适配RT-Thread SPI设备模型,移除loco_config依赖
 */
#ifndef APPLICATIONS_AUTOPILOT_LIBRARIES_DRIVERLIB_BAROSENSOR_DL_BARO_SPL06_H_
#define APPLICATIONS_AUTOPILOT_LIBRARIES_DRIVERLIB_BAROSENSOR_DL_BARO_SPL06_H_
#include "my_config.h"

#define CONTINUOUS_PRESSURE     1
#define CONTINUOUS_TEMPERATURE  2
#define CONTINUOUS_P_AND_T      3
#define PRESSURE_SENSOR     0
#define TEMPERATURE_SENSOR  1

struct spl0601_calib_param_t {
    int16_t c0;
    int16_t c1;
    int32_t c00;
    int32_t c10;
    int16_t c01;
    int16_t c11;
    int16_t c20;
    int16_t c21;
    int16_t c30;
};

struct spl0601_t {
    struct spl0601_calib_param_t calib_param;/**<calibration data*/
    uint8_t     chip_id; /**<chip id*/
    int32_t     i32rawPressure;
    int32_t     i32rawTemperature;
    int32_t     i32kP;
    int32_t     i32kT;
};

/* ===== 函数声明 ===== */
int    spl06_attach(const char *dev_name);   /* 绑定SPI设备句柄+配置参数 */
int    spl06_init(void);                      /* 初始化传感器 */
void   spl06_update(void);                    /* 一站式更新: 气压+温度+高度 */

uint8_t spl06_reg_read(rt_uint8_t addr);
void   spl06_reg_read_nbyte(rt_uint8_t addr, rt_uint8_t *rev_buf, rt_uint32_t len);
void   spl06_reg_write(rt_uint8_t addr, rt_uint8_t value);

float  spl0601_get_pressure(void);
float  spl0601_get_temperature(void);


/* ===== 高度估计接口 ===== */
float spl06_get_filtered_altitude(void);    /* 获取滤波后的高度 */
float spl06_get_vertical_velocity(void);    /* 获取垂直速度估计 */
void  spl06_reset_altitude(void);           /* 重置高度基准 */


#endif /* APPLICATIONS_AUTOPILOT_LIBRARIES_DRIVERLIB_BAROSENSOR_DL_BARO_SPL06_H_ */
