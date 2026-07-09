/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-04-09     HP       the first version
 */
#ifndef FLIGHT_CONTROL_FILGHT_CONTROLLER_H_
#define FLIGHT_CONTROL_FILGHT_CONTROLLER_H_

#include <rtthread.h>
#include "my_config.h"
/**
 * @brief 初始化并启动飞控系统
 *
 * 执行流程:
 *   1. 初始化4个电机PWM设备
 *   2. 初始化ICM20608传感器 (I2C2)
 *   3. 执行IMU零偏标定
 *   4. 初始化6轴级联PID控制器
 *   5. 创建500Hz主控线程 (fc_main)
 *
 * @return RT_EOK成功, RT_ERROR失败
 */
int flight_controller_start(void);

void fc_inject_command(CmdCode_e cmd, float param);
#include "algorithm/CL_Vector.h"           /* ★ 包含获得 attitude_t 定义 */
attitude_t fc_get_attitude(void);
/* ===== 定高控制对外接口 ===== */
void fc_set_alt_hold(bool enable);
void fc_set_target_altitude(float alt);
bool fc_get_alt_hold_status(void);

#endif /* FLIGHT_CONTROL_FILGHT_CONTROLLER_H_ */
