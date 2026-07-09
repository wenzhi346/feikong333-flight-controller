/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-04-09     HP       the first version
 */
/**
 * @file command_parser.c
 * @brief 指令解析器实现
 */
#include "command_parser.h"

#define DBG_TAG "cmd.parser"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>
#include <string.h>
#include "filght_controller.h"
#include "my_config.h"



static fc_target_t target = {
    .target_throttle = 0,
    .target_roll = 0,
    .target_pitch = 0,
    .target_yaw_rate = 0,
    .emergency_stop = false,
    .arm_request = false,
    .reset_attitude = false,
    .roll_bias = 0.0f,      /* ★ 新增：初始化为0 ★ */
    .pitch_bias = 0.0f,     /* ★ 新增：初始化为0 ★ */
};


void cmd_parser_init(void)
{
    memset(&target, 0, sizeof(target));
}

void cmd_parse(CmdCode_e cmd, float param)
{
    /* ★ 只清除紧急停机标志，arm_request和reset_attitude由飞控线程处理 ★ */
    target.emergency_stop = false;

    switch (cmd) {
    case CMD_ARM:  /* '1' - 解锁/电调上电 */
        target.arm_request = true;
        LOG_I("CMD: ARM requested");
        break;

    case CMD_THROTTLE_UP:  /* '2' - 上升 */
        target.target_throttle += param;
        if (target.target_throttle > THROTTLE_MAX)
            target.target_throttle = THROTTLE_MAX;
        LOG_I("CMD: Throttle UP -> %d", (int)target.target_throttle);
        break;

    case CMD_THROTTLE_DOWN:  /* '3' - 下降 */
        target.target_throttle -= param;
        if (target.target_throttle < THROTTLE_MIN)
            target.target_throttle = THROTTLE_MIN;
        LOG_I("CMD: Throttle DOWN -> %d", (int)target.target_throttle);
        break;

    case CMD_FORWARD:  /* '4' - 前进 (低头/俯仰正) */
        target.target_pitch += param;
        if (target.target_pitch > MAX_TILT_ANGLE_DEG)
            target.target_pitch = MAX_TILT_ANGLE_DEG;
        LOG_I("CMD: Forward -> pitch=%.1f°", target.target_pitch);
        break;

    case CMD_BACKWARD:  /* '5' - 后退 (抬头/俯仰负) */
        target.target_pitch -= param;
        if (target.target_pitch < -MAX_TILT_ANGLE_DEG)
            target.target_pitch = -MAX_TILT_ANGLE_DEG;
        LOG_I("CMD: Backward -> pitch=%.1f°", target.target_pitch);
        break;

    case CMD_RIGHT:  /* '7' - 右移 (右倾/横滚正) */
        target.target_roll += param;
        if (target.target_roll > MAX_TILT_ANGLE_DEG)
            target.target_roll = MAX_TILT_ANGLE_DEG;
        LOG_I("CMD: Right -> roll=%.1f°", target.target_roll);
        break;

    case CMD_LEFT:  /* '6' - 左移 (左倾/横滚负) */
        target.target_roll -= param;
        if (target.target_roll < -MAX_TILT_ANGLE_DEG)
            target.target_roll = -MAX_TILT_ANGLE_DEG;
        LOG_I("CMD: Left -> roll=%.1f°", target.target_roll);
        break;
    case 'c':  /* Center - 回中（所有目标归零） */
            target.target_roll = 0;
            target.target_pitch = 0;
            target.target_yaw_rate = 0;
            LOG_I("CMD: CENTER -> all targets reset to 0");
            break;


    case CMD_YAW_RIGHT:  /* '9' - 右旋 (偏航正) */
        target.target_yaw_rate = param;
        if (target.target_yaw_rate > MAX_YAW_RATE_DEGS)
            target.target_yaw_rate = MAX_YAW_RATE_DEGS;
        LOG_I("CMD: Yaw Right -> rate=%.1f°/s", target.target_yaw_rate);
        break;

    case CMD_YAW_LEFT:  /* '8' - 左旋 (偏航负) */
        target.target_yaw_rate = -param;
        if (target.target_yaw_rate < -MAX_YAW_RATE_DEGS)
            target.target_yaw_rate = -MAX_YAW_RATE_DEGS;
        LOG_I("CMD: Yaw Left -> rate=%.1f°/s", target.target_yaw_rate);
        break;

    case CMD_EMERGENCY_STOP:  /* '0' - 紧急停机 */
        target.emergency_stop = true;
        target.arm_request = false;         /* ★ 清除残留的ARM请求，防止触发2000μs校准 ★ */
        target.target_throttle = 0;
        target.target_roll = 0;
        target.target_pitch = 0;
        target.target_yaw_rate = 0;
        LOG_W("CMD: EMERGENCY STOP!!!");
        break;

    case CMD_RESET:  /* 'r' - 复位姿态目标 */
        target.reset_attitude = true;
        target.target_roll = 0;
        target.target_pitch = 0;
        target.target_yaw_rate = 0;
        LOG_I("CMD: Reset attitude");
        break;

    case CMD_STATUS:  /* 's' - 查询状态 */
        /* 通过comm_sendf回复 (在main.c中处理) */
        break;
    case 'a':  /* 切换定高模式 */
        fc_set_alt_hold(!fc_get_alt_hold_status());
        break;

    case 'A':  /* 设置目标高度 */
        if (param > 0 && param < 100) {
            fc_set_target_altitude(param);
        }
        break;

    case 't':  /* 切换直通测试模式（跳过PID，直接验证混控） */
        {
            extern bool mix_test_mode;
            mix_test_mode = !mix_test_mode;
            target.target_roll = 0;
            target.target_pitch = 0;
            target.target_yaw_rate = 0;
            LOG_I("CMD: Test mode %s", mix_test_mode ? "ON (direct mix)" : "OFF (PID)");
        }
        break;



    default:
        LOG_W("CMD: Unknown code '%c' (0x%02X)", cmd, (unsigned char)cmd);
        break;
    }
}

fc_target_t cmd_get_target(void)
{
    return target;
}
