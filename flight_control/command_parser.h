/**
 * @file command_parser.h
 * @brief TCP指令解析器 - 将字符指令转为飞控目标姿态
 */
#ifndef COMMAND_PARSER_H_
#define COMMAND_PARSER_H_

#include "my_config.h"
#include "algorithm/CL_Vector.h"

/* 飞控目标值结构体 */
typedef struct {
    float target_throttle;    /* 目标油门 (0~500) */
    float target_roll;        /* 目标横滚角 (°), 正值=右倾 */
    float target_pitch;       /* 目标俯仰角 (°), 正值=低头(前进) */
    float target_yaw_rate;    /* 目标偏航角速度 (°/s), 正值=右旋 */
    bool  emergency_stop;     /* 紧急停机标志 */
    bool  arm_request;        /* 解锁请求 */
    bool  reset_attitude;     /* 复位姿态请求 */
    float roll_bias;          /* Roll角零点偏移 (°)*/
    float pitch_bias;
} fc_target_t;


void cmd_parser_init(void);


void cmd_parse(CmdCode_e cmd, float param);

/**
 * @brief 获取当前飞控目标值
 */
fc_target_t cmd_get_target(void);

#endif /* COMMAND_PARSER_H_ */
