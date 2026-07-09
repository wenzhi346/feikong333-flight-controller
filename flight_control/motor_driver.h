/**
 * @file motor_driver.h
 * @brief 电机PWM驱动 - 适配星火一号的实际引脚
 */
#ifndef MOTOR_DRIVER_H_
#define MOTOR_DRIVER_H_

#include <rtthread.h>
#include <rtdevice.h>
#include "my_config.h"

/* 电机状态枚举 (对应ZMO原项目的motors.state) */
typedef enum {
    MOTOR_STATE_OFF = 0,      /* 已关闭/未解锁 (输出1000μs) */
    MOTOR_STATE_IDLE = 1,     /* 已解锁但未激活 (输出1100μs怠速) */
    MOTOR_STATE_ACTIVE = 2,   /* 正常飞行中 (PID控制) */
} MotorState_e;

/**
 * @brief 初始化所有电机PWM
 * @return RT_EOK成功
 */
int motor_init_all(void);

/**
 * @brief 设置单个电机脉宽
 * @param motor_id  电机编号 (0~3)
 * @param pulse_ns  脉冲宽度 (ns)
 */
void motor_set_pulse(int motor_id, uint32_t pulse_ns);

/**
 * @brief 设置所有电机相同脉宽
 * @param pulse_ns 脉冲宽度 (ns)
 */
void motor_set_all(uint32_t pulse_ns);

/**
 * @brief 设置电机状态
 */
void motor_set_state(MotorState_e state);

/**
 * @brief 获取当前电机状态
 */
MotorState_e motor_get_state(void);

/**
 * @brief X型四轴混合输出
 * @param throttle  总油门 (0~500, 对应1000~1500μs范围)
 * @param roll      Roll输出 (-400~+400)
 * @param pitch     Pitch输出 (-400~+400)
 * @param yaw       Yaw输出   (-400~+400)
 */
void motor_mix_output(float throttle, float roll, float pitch, float yaw);

/**
 * @brief 复位混控器速率限制器（紧急停机或ARM后调用，防止旧值残留）
 */
void motor_mix_reset(void);

int motor_esc_arm_sequence(void);


#endif /* MOTOR_DRIVER_H_ */
