/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 */
#include "my_config.h"
#include "CL_Vector.h"
#include "CL_ADRC.h"
#include "CL_PID.h"
#include "CL_Math.h"

#define DBG_TAG "PID"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* ===== pid_struct 初始化 ===== */
void pidInit(pid_struct* pid, float kp, float ki, float kd,
             int16_t eLimit, int16_t iLimit,
             int16_t outputLimit, float dt,
             bool enableDFilter, float cutoffFreq)
{
    pid->target     = 0;
    pid->error      = 0;
    pid->integral   = 0;   /* 正确成员名 */
    pid->derivative = 0;
    pid->output     = 0;
    pid->eLimit     = eLimit;
    pid->iLimit     = iLimit;
    pid->outputLimit = outputLimit;  /* 正确成员名 */
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->dt = dt;
    pid->isAngle = (eLimit == 30);

    /* ★ 不调用 TD_Init，结构体里没有 TD 类型成员 */
    pid->TD_x1 = 0.0f;
    pid->TD_x2 = 0.0f;
}

pid_struct pid[Pid_Num];

/* ===== 角速率环 PID（独立积分数组）===== */
float rate_integral[3] = {0.0f, 0.0f, 0.0f};

float pid_rate_updata(pid_struct *p, float target, float measurement)
{
    float error = target - measurement;

    /* 误差限幅 */
    if (error > 90.0f)  error = 90.0f;
    if (error < -90.0f) error = -90.0f;

    /* 判断当前轴 */
    int axis = 0;
    if (p == &pid[ROL_RATE])      axis = 0;
    else if (p == &pid[PIT_RATE]) axis = 1;
    else                           axis = 2;

    /* 积分累加 */
    rate_integral[axis] += error * p->dt;

    /* 积分限幅（使用 pidInit 设置的参数）*/
    float integ_limit = (p->iLimit > 0) ? (float)(p->iLimit) / p->Ki : 200.0f / p->Ki;
    if (rate_integral[axis] >  integ_limit) rate_integral[axis] =  integ_limit;
    if (rate_integral[axis] < -integ_limit) rate_integral[axis] = -integ_limit;

    /* PI 输出（使用 pidInit 设置的 Kp/Ki）*/
    float output = p->Kp * error + p->Ki * rate_integral[axis];

    /* 输出限幅（用结构体成员 outputLimit）*/
    if (output >  p->outputLimit) output =  p->outputLimit;
    if (output < -p->outputLimit) output = -p->outputLimit;

    /* 写回结构体用于调试打印 */
    p->target    = target;
    p->error     = error;
    p->integral  = rate_integral[axis];
    p->output    = output;

    return output;
}

/* ===== 角度环 PID ===== */
float pid_angle_updata(pid_struct *pid, float target,
                         float measurement, float measurement_dis)
{
    float error = target - measurement;
    pid->target = target;
    pid->error  = error;

    /* 静止检测：误差小 + 陀螺仪小 → 衰减积分 */
    float abs_error = fabsf(error);
    float gyro_mag = fabsf(measurement_dis);

    if (abs_error < 0.2f && gyro_mag < 0.1f) {
        pid->integral *= 0.90f;  /* 10% 衰减 */
    } else {
        /* Anti-Windup */
        float protect_thresh = pid->iLimit * 0.3f;
        if (fabsf(pid->integral) > protect_thresh && abs_error < 5.0f) {
            if ((pid->integral > 0 && error > 0) ||
                (pid->integral < 0 && error < 0)) {
                pid->integral *= 0.85f;
            } else {
                pid->integral += error * pid->dt;
            }
        } else {
            pid->integral += error * pid->dt;
        }
    }

    /* 积分硬限制 */
    if (pid->iLimit != 0) {
        if (pid->integral >  pid->iLimit) pid->integral =  pid->iLimit;
        if (pid->integral < -pid->iLimit) pid->integral = -pid->iLimit;
    }

    /* PID 输出（暂不使用微分项，Kd=0）*/
    pid->output = pid->Kp * error + pid->Ki * pid->integral;

    /* 输出限幅 */
    if (pid->output >  pid->outputLimit) pid->output =  pid->outputLimit;
    if (pid->output < -pid->outputLimit) pid->output = -pid->outputLimit;

    return pid->output;
}

/* ===== 偏航角 PID ===== */
float pid_yaw_updata(pid_struct *pid, float measurement)
{
    pid->error = pid->target - measurement;

    /* 偏航角最小角度处理 */
    if (pid->error >= +180) pid->error -= 360;
    if (pid->error <= -180) pid->error += 360;

    /* 积分 */
    pid->integral += pid->error * pid->dt;

    /* 积分限幅 */
    if (pid->iLimit != 0) {
        if (pid->integral >  pid->iLimit) pid->integral =  pid->iLimit;
        if (pid->integral < -pid->iLimit) pid->integral = -pid->iLimit;
    }

    /* 微分（用静态变量保存上次误差）*/
    static float last_yaw_error = 0.0f;
    pid->derivative = (pid->error - last_yaw_error) / pid->dt;
    last_yaw_error = pid->error;

    /* PID 输出 */
    pid->output = pid->Kp * pid->error
                 + pid->Ki * pid->integral
                 + pid->Kd * pid->derivative;

    /* 输出限幅 */
    if (pid->output >  pid->outputLimit) pid->output =  pid->outputLimit;
    if (pid->output < -pid->outputLimit) pid->output = -pid->outputLimit;

    return pid->output;
}

/* ===== 位置式 PID（高度环等）===== */
float pid_pos_updata(pid_struct *pid, float target, float measurement)
{
    pid->target = target;
    pid->error  = target - measurement;

    /* 误差限幅 */
    if (pid->eLimit != 0) {
        if (pid->error >  pid->eLimit) pid->error =  pid->eLimit;
        if (pid->error < -pid->eLimit) pid->error = -pid->eLimit;
    }

    /* 积分 */
    pid->integral += pid->error * pid->dt;

    /* 积分限幅 */
    if (pid->iLimit != 0) {
        if (pid->integral >  pid->iLimit) pid->integral =  pid->iLimit;
        if (pid->integral < -pid->iLimit) pid->integral = -pid->iLimit;
    }

    /* 微分 */
    static float last_pos_error = 0.0f;
    float derivative = (pid->error - last_pos_error) / pid->dt;
    pid->derivative = derivative;
    last_pos_error = pid->error;

    /* PID 输出 */
    pid->output = pid->Kp * pid->error
                 + pid->Ki * pid->integral
                 + pid->Kd * pid->derivative;

    /* 输出限幅 */
    if (pid->output >  pid->outputLimit) pid->output =  pid->outputLimit;
    if (pid->output < -pid->outputLimit) pid->output = -pid->outputLimit;

    return pid->output;
}

/* ===== PID 重置 ===== */
void pid_reset(pid_struct* pid)
{
    pid->target   = 0;
    pid->error    = 0;
    pid->integral = 0;
    pid->derivative = 0;
    pid->output   = 0;

    /* 同时清除角速率环的独立积分 */
    rate_integral[0] = 0.0f;
    rate_integral[1] = 0.0f;
    rate_integral[2] = 0.0f;
}

void pid_reset_integral(pid_struct* pid)
{
    pid->integral = 0;
}

void pid_set_integral(pid_struct* pid, int integral)
{
    pid->integral = (float)integral;
}
