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
 * @file motor_driver.c
 * @brief 电机驱动实现 - 适配星火一号的 PWM2(TIM2) + PWM14(TIM14)
 */
#include "motor_driver.h"

#include <drivers/rt_drv_pwm.h>
#include "my_config.h"


#define DBG_TAG "motor.driver"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* ===== 电机设备句柄 ===== */
static struct rt_device_pwm *motor_dev[4];   /* 4个电机的设备句柄 */
static MotorState_e motor_state = MOTOR_STATE_OFF;

/* 电机信息表: [设备名, 通道号] */
static const struct {
    const char *dev_name;
    int channel;
} motor_cfg[] = {
    {MOTOR_DEV_NAME,  MOTOR1_CH},   /* M1: pwm2 ch3 */
    {MOTOR_DEV_NAME,  MOTOR2_CH},   /* M2: pwm2 ch4 */
    {MOTOR_DEV_NAME,  MOTOR3_CH},   /* M3: pwm2 ch2 */
    {MOTOR4_DEV_NAME, MOTOR4_CH},   /* M4: pwm3 ch1 (PA6) */

};

/* 当前各电机的基础脉宽(不含混合量), 用于调试 */
uint32_t current_pulse_ns[4] = {PWM_PULSE_MIN_NS, PWM_PULSE_MIN_NS,
                                PWM_PULSE_MIN_NS, PWM_PULSE_MIN_NS};   /* 去掉static, 供main.c诊断使用 */

/* 互斥锁 */
static rt_mutex_t motor_mtx = RT_NULL;

/* ===== X型四轴混合公式 (用户最新布局) ===== */
/*
 *  布局:
 *       前方 ↑
 *  M1(CW) ●────● M2(CCW)    前侧
 *  M4(CCW)●────● M3(CW)     后侧
 *
 *  混合公式:
 *   M1(前左 CW)  = throttle - roll - pitch - yaw
 *   M2(前右 CCW) = throttle + roll - pitch + yaw
 *   M3(后右 CW)  = throttle + roll + pitch - yaw
 *   M4(后左 CCW) = throttle - roll + pitch + yaw
 *
 *  验证:
 *   前进(+pitch): M3↑M4↑(后升), M1↓M2↓(前降) ✓
 *   右移(+roll):  M2↑M3↑(右升), M1↓M4↓(左降) ✓
 *   右旋(+yaw):   M1↓M3↓(CW减), M2↑M4↑(CCW加) ✓
 */

/**
 * @brief 电调校准/解锁
 *
 * ★ 首次ARM执行完整电调校准 (2000μs×5s + 1000μs×3s)
 * ★ 后续ARM跳过校准直接进入IDLE，防止侧翻后重新上电时桨叶全速旋转
 */
int motor_esc_arm_sequence(void)
{
    static bool first_calib_done = false;

    if (!first_calib_done) {
        /* ===== 首次：完整电调校准 ===== */
        LOG_I("============================================");
        LOG_I("    FIRST ARM: ESC Calibration");
        LOG_I("============================================");
        LOG_I("[ESC] Step 1: MAX throttle (2000us) for 5s");

        rt_mutex_take(motor_mtx, RT_WAITING_FOREVER);

        for (int i = 0; i < 4; i++) {
            rt_pwm_set(motor_dev[i], motor_cfg[i].channel,
                       PWM_PERIOD_NS, PWM_PULSE_MAX_NS);
            current_pulse_ns[i] = PWM_PULSE_MAX_NS;
        }
        rt_thread_mdelay(5000);

        LOG_I("[ESC] Step 2: MIN throttle (1000us) for 3s...");

        for (int i = 0; i < 4; i++) {
            rt_pwm_set(motor_dev[i], motor_cfg[i].channel,
                       PWM_PERIOD_NS, PWM_PULSE_MIN_NS);
            current_pulse_ns[i] = PWM_PULSE_MIN_NS;
        }
        rt_thread_mdelay(3000);

        motor_state = MOTOR_STATE_IDLE;
        motor_set_all(PWM_PULSE_MIN_NS);
        rt_mutex_release(motor_mtx);

        first_calib_done = true;
        LOG_I("[ESC] ===== First ARM complete (calibrated) =====");
    } else {
        /* ===== 后续：跳过校准，直接IDLE ===== */
        LOG_I("[ESC] Skipping calibration (already done), direct IDLE");
        rt_mutex_take(motor_mtx, RT_WAITING_FOREVER);
        motor_state = MOTOR_STATE_IDLE;
        motor_set_all(PWM_PULSE_MIN_NS);
        rt_mutex_release(motor_mtx);
        LOG_I("[ESC] ===== ARM complete (fast) =====");
    }

    return RT_EOK;
}



int motor_init_all(void)
{
    motor_mtx = rt_mutex_create("motor_mtx", RT_IPC_FLAG_FIFO);
    if (!motor_mtx) return RT_ERROR;

    rt_mutex_take(motor_mtx, RT_WAITING_FOREVER);

    for (int i = 0; i < 4; i++) {
        /* 查找PWM设备 */
        motor_dev[i] = (struct rt_device_pwm *)rt_device_find(motor_cfg[i].dev_name);
        if (!motor_dev[i]) {
            LOG_E("Motor%d: device '%s' not found!", i+1, motor_cfg[i].dev_name);
            rt_mutex_release(motor_mtx);
            return RT_ERROR;
        }

        /* 设置周期=20ms(50Hz), 初始脉宽=最小值(1000μs=停止信号) */
        if (rt_pwm_set(motor_dev[i], motor_cfg[i].channel,
                       PWM_PERIOD_NS, PWM_PULSE_MIN_NS) != RT_EOK) {
            LOG_E("Motor%d: pwm_set failed!", i+1);
            rt_mutex_release(motor_mtx);
            return RT_ERROR;
        }

        /* 使能该通道 */
        if (rt_pwm_enable(motor_dev[i], motor_cfg[i].channel) != RT_EOK) {
            LOG_E("Motor%d: pwm_enable failed!", i+1);
            rt_mutex_release(motor_mtx);
            return RT_ERROR;
        }

        current_pulse_ns[i] = PWM_PULSE_MIN_NS;
        LOG_I("Motor%d: %s ch%d OK", i+1, motor_cfg[i].dev_name, motor_cfg[i].channel);
    }

    motor_state = MOTOR_STATE_OFF;
    rt_mutex_release(motor_mtx);
    LOG_I("All motors initialized (OFF state)");
    return RT_EOK;
}

void motor_set_pulse(int id, uint32_t pulse_ns)
{
    if (id < 0 || id >= 4 || !motor_dev[id]) return;

    /* 限幅 */
    if (pulse_ns < PWM_PULSE_MIN_NS) pulse_ns = PWM_PULSE_MIN_NS;
    if (pulse_ns > PWM_PULSE_MAX_NS) pulse_ns = PWM_PULSE_MAX_NS;

    current_pulse_ns[id] = pulse_ns;
    rt_pwm_set(motor_dev[id], motor_cfg[id].channel, PWM_PERIOD_NS, pulse_ns);
}

void motor_set_all(uint32_t pulse_ns)
{
    rt_mutex_take(motor_mtx, RT_WAITING_FOREVER);
    for (int i = 0; i < 4; i++) {
        motor_set_pulse(i, pulse_ns);
    }
    rt_mutex_release(motor_mtx);
}

void motor_set_state(MotorState_e new_state)
{
    motor_state = new_state;

    switch (new_state) {
    case MOTOR_STATE_OFF:
        motor_set_all(PWM_PULSE_MIN_NS);  /* 1000μs = 停止 */
        break;
    case MOTOR_STATE_IDLE:
        motor_set_all(PWM_PULSE_MIN_NS); /* 1000μs = 停止 (无怠速，油门全由UI控制) */
        break;
    case MOTOR_STATE_ACTIVE:
        /* 由motor_mix_output控制 */
        break;
    }
}

MotorState_e motor_get_state(void) { return motor_state; }

//void motor_mix_output(float throttle, float roll, float pitch, float yaw)
//{
//    /*
//     * throttle: 基础油门 (0~500, 对应1000~1500μs增量)
//     * roll/pitch/yaw: PID输出 (-400~+400)
//     * 最终输出 = 基础油门 + 混合量, 范围 [0, 1000]
//     */
//
//    float mix[4];
//    float base = throttle;  /* 基础油门值 */
//
//    /* X型四轴混合 */
//    mix[0] = base - roll + pitch - yaw;  /* M1: 右前 */
//    mix[1] = base + roll + pitch + yaw;  /* M2: 左前 */
//    mix[2] = base + roll - pitch - yaw;  /* M3: 左后 */
//    mix[3] = base - roll - pitch + yaw;  /* M4: 右后 */
//
//    /* ===== 添加调试输出（使用LOG宏支持浮点）===== */
//    LOG_I("[MIX] base=%.0f roll=%.1f pitch=%.1f yaw=%.1f",
//           base, roll, pitch, yaw);
//    LOG_I("[MIX] raw: M1=%.0f M2=%.0f M3=%.0f M4=%.0f",
//           mix[0], mix[1], mix[2], mix[3]);
//
//    rt_mutex_take(motor_mtx, RT_WAITING_FOREVER);
//
//    for (int i = 0; i < 4; i++) {
//        int out_us;
//
//        if (motor_state == MOTOR_STATE_OFF) {
//            out_us = 1000;  /* 停止 */
//        } else if (motor_state == MOTOR_STATE_IDLE) {
//            out_us = 1100;  /* 怠速 */
//        } else {
//            /* ACTIVE状态: 基础1000μs + 混合输出(单位:μs) */
//            out_us = 1000 + (int)mix[i];
//
//            /* 限幅 */
//            if (out_us < 1000) {
//                LOG_W("[MIX] M%d clamped to 1000 (raw=%.0f)", i+1, mix[i]);
//                out_us = 1000;
//            }
//            if (out_us > 2000) {
//                LOG_W("[MIX] M%d clamped to 2000 (raw=%.0f)", i+1, mix[i]);
//                out_us = 2000;
//            }
//        }
//
//        current_pulse_ns[i] = (uint32_t)(out_us * 1000);  /* μs → ns */
//        rt_pwm_set(motor_dev[i], motor_cfg[i].channel,
//                   PWM_PERIOD_NS, current_pulse_ns[i]);
//    }
//
//    rt_mutex_release(motor_mtx);
//}

/* ★ 混控器速率限制器（文件级，供 motor_mix_reset 访问） ★ */
static int32_t mix_last_mix[4] = {0, 0, 0, 0};

/* ★ 复位速率限制器 ★ */
void motor_mix_reset(void)
{
    for (int i = 0; i < 4; i++) mix_last_mix[i] = 0;
}

void motor_mix_output(float throttle, float roll, float pitch, float yaw)
{
//    /* ★ 添加调试日志 ★ */
//    static uint32_t mix_debug_tick = 0;
//    if (rt_tick_get() - mix_debug_tick > 500) {
//        rt_kprintf("[MIX_INPUT] thr=%d roll=%d pit=%d yaw=%d (raw)\n",
//                   (int)(throttle * 10),
//                   (int)(roll * 10),
//                   (int)(pitch * 10),
//                   (int)(yaw * 10));
//        mix_debug_tick = rt_tick_get();
//    }

    int32_t mix[4];
    /* ★ 混控公式★
     *  前倾(Pitch负) → M1↑M2↑前侧升 ✅
     *  后仰(Pitch正) → M1↓M2↓前侧降 ✅
     *  左倾(Roll负)  → M1↑M4↑左侧升 ✅
     *  右倾(Roll正)  → M1↓M4↓左侧降 ✅
     */
    mix[0] = throttle + roll + pitch + (-yaw);      /* M1 前左 CW */
    mix[1] = throttle + (-roll) + pitch + yaw;      /* M2 前右 CCW */
    mix[2] = throttle + (-roll) + (-pitch) + (-yaw);  /* M3 后右 CW */
    mix[3] = throttle + roll + (-pitch) + yaw;      /* M4 后左 CCW */

    int32_t max_delta = 55;  // 每次最多变化55us

    for (int i = 0; i < 4; i++) {
        int32_t delta = mix[i] - mix_last_mix[i];
        if (delta > max_delta)  mix[i] = mix_last_mix[i] + max_delta;
        if (delta < -max_delta) mix[i] = mix_last_mix[i] - max_delta;
        mix_last_mix[i] = mix[i];
    }
    /* 将内部值转换为us */
    for (int i = 0; i < 4; i++) {
        mix[i] = (int32_t)(1000 + mix[i]);  /* 1000us基准 + 控制量 */

        /* ★ 限幅 ★ */
        if (mix[i] < 1000) mix[i] = 1000;
        if (mix[i] > 2000) mix[i] = 2000;
    }

//    /* ★ 打印最终PWM值 ★ */
//    static uint32_t motor_debug_tick = 0;
//    if (rt_tick_get() - motor_debug_tick > 500) {
//        rt_kprintf("[MOTOR] M1=%d M2=%d M3=%d M4=%d\n",
//                   mix[0], mix[1], mix[2], mix[3]);
//        motor_debug_tick = rt_tick_get();
//    }

    /* 原有PWM输出... */
    rt_mutex_take(motor_mtx, RT_WAITING_FOREVER);
    for (int i = 0; i < 4; i++) {
        current_pulse_ns[i] = (uint32_t)(mix[i] * 1000);  /* μs → ns */
        rt_pwm_set(motor_dev[i], motor_cfg[i].channel,
                   PWM_PERIOD_NS, current_pulse_ns[i]);
    }
    rt_mutex_release(motor_mtx);
}


