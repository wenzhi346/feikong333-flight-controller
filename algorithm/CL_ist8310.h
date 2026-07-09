/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2022-10-01     Administrator       the first version
 */

#ifndef APPLICATIONS_AUTOPILOT_LIBRARIES_DRIVERLIB_COMPASSSENSOR_DL_COMPASS_IST8310_H_
#define APPLICATIONS_AUTOPILOT_LIBRARIES_DRIVERLIB_COMPASSSENSOR_DL_COMPASS_IST8310_H_

#include "CL_Vector.h"
#include "my_config.h"

/* 磁力计数据结构 */
typedef struct {
    Vector3i16  raw;        /* 原始数据 */
    Vector3f    magn;       /* 校准后的磁力计数据 (μT) */
    uint8_t     healthy;    /* 健康标志 */
} magnetometer_t;

/* 初始化函数 */
int ist8310Init(void);

/* 读取原始数据 */
int ist8310_get_magn_raw(Vector3i16 *raw_magn);

/* 读取校准后的数据 */
int ist8310_get_magn(Vector3f *magn);

/* 全局变量 */
extern magnetometer_t mag;
extern uint8_t Mag_Health;

#endif /* APPLICATIONS_AUTOPILOT_LIBRARIES_DRIVERLIB_COMPASSSENSOR_DL_COMPASS_IST8310_H_ */
