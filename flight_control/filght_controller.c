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
 * @file flight_controller.c
 * @brief  - IMU+AHRS+PID++TCP
 */
#include "filght_controller.h"
#include "my_config.h"

#include "../comm/comm_interface.h"

#include "command_parser.h"
#include "imu_adapter.h"
#include "motor_driver.h"

/* ===== ZMO ===== */
#include "algorithm/CL_AHRS.h"
#include "algorithm/CL_PID.h"
#include "algorithm/CL_Vector.h"
#include "algorithm/CL_spl06.h"

#if USE_IST8310_MAG
#include "algorithm/CL_ist8310.h"
#endif

/* =====  ===== */
bool   alt_hold_enabled = false;
float  target_altitude  = 0.0f;
pid_struct pid_alt;
pid_struct pid_vel;

#define DBG_TAG "flight.ctrl"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>

/* =====  ===== */
static rt_thread_t fc_thread = RT_NULL;
static uint32_t   fc_tick   = 0;

static Vector3f  imu_gyro;
static Vector3f  imu_acce;
static state_t   fc_state;  /* ahrs_update_attitude */

extern pid_struct pid[Pid_Num];  /* CL_PID.c */

extern uint32_t current_pulse_ns[4];  /*   motor_driver.c  */

static fc_target_t fc_target = {0};
static MotorState_e arming_state = MOTOR_STATE_OFF;
static uint32_t    last_cmd_tick = 0;
static float       ramped_throttle = 0.0f;  /* 油门软启动值 */
/* =====  ===== */
static void fc_sensor_update(void);
static void fc_attitude_update(void);
static void fc_pid_run(void);
static void fc_safety_check(void);
static void fc_motor_output(void);
static void pid_params_init(void);
static void fc_altitude_hold(void);

/* =====  ===== */
void fc_inject_command(CmdCode_e cmd, float param)
{
    LOG_I("[INJECT] cmd='%c' param=%d", cmd, (int)param);

    /* ★ 每次新指令到来，记录旧的指令值 ★ */
    static fc_target_t prev_target = {0};
    fc_target_t old_target = fc_target;

    cmd_parse(cmd, param);
    last_cmd_tick = fc_tick;
    fc_target = cmd_get_target();

    /* ★ 检测指令是否变化——如果变化则清零积分 ★ */
    bool cmd_changed = (old_target.target_roll != fc_target.target_roll)
                    || (old_target.target_pitch != fc_target.target_pitch)
                    || (old_target.target_yaw_rate != fc_target.target_yaw_rate)
                    || (old_target.target_throttle != fc_target.target_throttle);

    if (cmd_changed) {
        /* 清零所有PID积分，防止残留积分污染新指令 */
        for (int i = 0; i < Pid_Num; i++) {
            pid_reset(&pid[i]);
        }
        /* 同时清零速率环独立积分 */
        extern float rate_integral[3];
        rate_integral[0] = 0.0f;
        rate_integral[1] = 0.0f;
        rate_integral[2] = 0.0f;
        LOG_I("[CLEAN] All integrals reset for new command");
    }

    LOG_I("[INJECT] after: roll=%d pitch=%d yaw=%d thr=%d",
          (int)(fc_target.target_roll * 10),
          (int)(fc_target.target_pitch * 10),
          (int)(fc_target.target_yaw_rate * 10),
          (int)fc_target.target_throttle);
}

/* =====  ===== */
static void fc_thread_entry(void *param)
{
    uint32_t calib_tick = 0;

    LOG_I("===== Flight Controller Thread Started (500Hz) =====");
    LOG_I("Waiting for IMU calibration...");

    while (!imu_is_calibrated()) {
        rt_thread_mdelay(1);
        calib_tick++;
        if (calib_tick % 500 == 0) {
            LOG_W("Still waiting for calibration... (tick=%lu)", calib_tick);
        }
    }
    LOG_I("IMU Calibration complete! Entering flight loop.");

    while (1) {
        rt_thread_mdelay(1);
        fc_tick++;

        if (fc_tick % 2 != 0) continue;

        fc_sensor_update();
        fc_attitude_update();
        fc_safety_check();

        /*  */
        /*  */
        if (fc_target.arm_request && arming_state == MOTOR_STATE_OFF) {
            /* ===== 解锁前安全检查 ===== */
            attitude_t pre_att = get_ahrs_eulerAngles();
            if (fabsf(pre_att.roll) > 20.0f || fabsf(pre_att.pitch) > 20.0f) {
                LOG_W("PRE-ARM FAILED: Drone not level! R=%.1f P=%.1f",
                       pre_att.roll, pre_att.pitch);
                fc_target.arm_request = false;
                /* 红灯闪烁3次提示倾斜过大 */
                for (int _i = 0; _i < 3; _i++) {
                    rt_pin_write(PIN_LED2, PIN_LOW);
                    rt_thread_mdelay(150);
                    rt_pin_write(PIN_LED2, PIN_HIGH);
                    rt_thread_mdelay(150);
                }
                continue;
            }
            LOG_I(">>> ARM REQUESTED: Starting ESC sequence... <<<");
            motor_esc_arm_sequence();
            motor_mix_reset();              /* ★ ARM后复位混控速率限制器 ★ */
            for (int i = 0; i < Pid_Num; i++) {
                pid_reset(&pid[i]);
            }
            ahrs_reset_full();
            LOG_I(">>> AHRS RESET after ESC calibration <<<");

            /*  A  */
            attitude_t att_at_arm = get_ahrs_eulerAngles();
            fc_target.roll_bias  = att_at_arm.roll;   //  1.04
            fc_target.pitch_bias = att_at_arm.pitch;   //  0.07
            rt_kprintf(">>> BIAS RECORDED: R=%d.%02d P=%d.%02d <<<\n",
                       (int)fc_target.roll_bias,
                       (int)(fabsf(fc_target.roll_bias) * 100) % 100,
                       (int)fc_target.pitch_bias,
                       (int)(fabsf(fc_target.pitch_bias) * 100) % 100);


            arming_state = MOTOR_STATE_IDLE;
            LOG_I(">>> ARMED! Motors IDLE (ready for throttle) <<<");
            fc_target.arm_request = false;
        }


        /*  */
        if (fc_target.emergency_stop) {
            motor_set_state(MOTOR_STATE_OFF);
            arming_state = MOTOR_STATE_OFF;
            motor_mix_reset();               /* ★ 复位混控速率限制器 ★ */
            ahrs_reset_full();              /* ★ 紧急停机时也复位AHRS ★ */
            LOG_W("!!! EMERGENCY: ALL MOTORS OFF !!!");
            for (int i = 0; i < PID_NUM; i++)
                pid_reset(&pid[i]);
            fc_target.emergency_stop = false;
            fc_target.arm_request = false;    /* 防止紧急停机后残留ARM请求 */
        }

        /*  */
        if (fc_target.reset_attitude) {
            for (int i = 0; i < PID_NUM; i++)
                pid_reset_integral(&pid[i]);
            LOG_I("Attitude targets reset");
            fc_target.reset_attitude = false;
        }

        /*  */
        if (arming_state == MOTOR_STATE_IDLE && fc_target.target_throttle > 10) {
            motor_set_state(MOTOR_STATE_ACTIVE);
            ramped_throttle = 0.0f;             /* 从0开始软启动（1000μs基准） */
            /* ★ 清零PID积分，防止地面积分饱和导致起飞侧翻 ★ */
            for (int i = 0; i < Pid_Num; i++) {
                pid_reset(&pid[i]);
            }
            extern float rate_integral[3];
            for (int i = 0; i < 3; i++) rate_integral[i] = 0.0f;
            arming_state = MOTOR_STATE_ACTIVE;
            LOG_I(">>> FLIGHT ACTIVE <<<");
        } else if (arming_state == MOTOR_STATE_ACTIVE && fc_target.target_throttle <= 5) {
            motor_set_state(MOTOR_STATE_IDLE);
            arming_state = MOTOR_STATE_IDLE;
            LOG_I(">>> Back to IDLE <<<");
        }

        /* ===== 引用TCP socket状态（定义在main.c） ===== */
extern int g_tcp_sock;

/* ===== 失控保护 (FAILSAFE)：TCP断连 → 缓降 ===== */
        static bool failsafe_active = false;

        if (arming_state == MOTOR_STATE_ACTIVE) {

            if (g_tcp_sock < 0 && !failsafe_active) {
                failsafe_active = true;
                LOG_W("!!! FAILSAFE: TCP disconnected! Reducing throttle... !!!");
            }

            if (failsafe_active) {
                /* 缓慢收油门（1单位/周期 = 250/s）*/
                if (fc_target.target_throttle > 0) {
                    fc_target.target_throttle -= 1.0f;
                    if (fc_target.target_throttle < 0) fc_target.target_throttle = 0;
                }
                /* 快速回中姿态 */
                fc_target.target_roll     *= 0.90f;
                fc_target.target_pitch    *= 0.90f;
                fc_target.target_yaw_rate *= 0.90f;

                /* TCP重新连接 → 取消失控保护 */
                if (g_tcp_sock >= 0) {
                    failsafe_active = false;
                    LOG_I("FAILSAFE cancelled - TCP reconnected");
                }
            }
        } else {
            failsafe_active = false;  /* 非飞行状态自动复位 */
        }

        /* PID */
        if (arming_state == MOTOR_STATE_ACTIVE) {
            fc_pid_run();
            if (ALT_HOLD_AVAILABLE && alt_hold_enabled) {
                fc_altitude_hold();
            }
        }

        /*  */
        fc_motor_output();
    }
}

/* =====  ===== */
static void fc_sensor_update(void)
{
    if (imu_read(&imu_gyro, &imu_acce) != RT_EOK) {
        LOG_W("[SENSOR] ICM20608 read FAILED!");
        return;
    }

    static uint32_t gyro_log_tick = 0;
    if (fc_tick - gyro_log_tick >= 500) {
        rt_kprintf("[GYRO] x=%d.%04d y=%d.%04d z=%d.%04d\n",
                   (int)imu_gyro.x, (int)(fabsf(imu_gyro.x) * 10000) % 10000,
                   (int)imu_gyro.y, (int)(fabsf(imu_gyro.y) * 10000) % 10000,
                   (int)imu_gyro.z, (int)(fabsf(imu_gyro.z) * 10000) % 10000);
        gyro_log_tick = fc_tick;
    }

    if (USE_SPL06_BARO) {
        spl06_update();
    }
}

/* =====  ===== */
static void fc_attitude_update(void)
{
    sensorData_t sdata;
    sdata.gyro = imu_gyro;
    sdata.acce = imu_acce;

#if USE_IST8310_MAG
    /* 磁力计数据（每20个周期读一次 ≈12.5Hz，避免6ms延时拖慢飞控）*/
    static uint32_t mag_tick = 0;
    static float mag_cache[3] = {0, 0, 0};
    mag_tick++;
    if (mag_tick >= 20) {
        mag_tick = 0;
        float mag_data[3] = {0};
        if (ist8310_read_mag(mag_data) == RT_EOK) {
            mag_cache[0] = mag_data[0];
            mag_cache[1] = mag_data[1];
            mag_cache[2] = mag_data[2];
        }
    }
    sdata.magn.x = mag_cache[0];
    sdata.magn.y = mag_cache[1];
    sdata.magn.z = mag_cache[2];
#endif

    /*  ahrs_update_attitude  */
    ahrs_update_attitude(&sdata, &fc_state, 0.002f);  /* 500Hz = 0.002s */
}

/* ===== PID ===== */
static void fc_pid_run(void)
{
    attitude_t att = get_ahrs_eulerAngles();

        /*    */
        static uint32_t abnormal_tick = 0;
        static uint32_t gyro_fault_tick = 0;
        if (fabsf(att.roll) > 20.0f || fabsf(att.pitch) > 20.0f) {
            abnormal_tick++;

            if (abnormal_tick > 250) {  /* 250tick × 4ms = 1.0秒（原0.5秒，给起飞更多恢复时间） */
                LOG_W("SAFETY: Attitude diverged! R=%.1f P=%.1f Triggering reset",
                      att.roll, att.pitch);

                /*  */
                ahrs_reset_full();        /* AHRS */
                for (int i = 0; i < Pid_Num; i++) {
                    pid_reset(&pid[i]);   /* PID */
                }
                fc_target.emergency_stop = true;  /*  */
                abnormal_tick = 0;
            }

            /*  */
            for (int i = 0; i < Pid_Num; i++) {
                pid[i].output = 0;
            }
            return;  /* PID */
        } else {
            abnormal_tick = 0;  /*  */
        }

        /* 陀螺仪异常检测：200°/s以上才触发，防止正常飞行误触发 */
        if (fabsf(imu_gyro.x) > 200.0f || fabsf(imu_gyro.y) > 200.0f || fabsf(imu_gyro.z) > 200.0f) {
            gyro_fault_tick++;
            if (gyro_fault_tick > 10) {  /*  5  */
                LOG_W("SAFETY: Gyro spike! Resetting AHRS + PID");

                /*  AHRS  */
                ahrs_reset_full();

                /* PID */
                for (int i = 0; i < Pid_Num; i++) {
                    pid_reset(&pid[i]);
                }
                extern float rate_integral[3];
                for (int i = 0; i < 3; i++) rate_integral[i] = 0;

                gyro_fault_tick = 0;
                return;  /* PID */
            }
        } else {
            gyro_fault_tick = 0;
        }




        /* ===== Target  + PID =====
         * PID
         */
        if (fc_tick - last_cmd_tick > 150) {  /* 150tick = 0.3  */

            /* 5% */
            float RETURN_RATE = 0.95f;
            float DEADZONE = 0.3f;

            /* Roll  */
            if (fabsf(fc_target.target_roll) > DEADZONE) {
                fc_target.target_roll *= RETURN_RATE;
                if (fabsf(fc_target.target_roll) < DEADZONE) {
                    fc_target.target_roll = 0.0f;
                }
            }

            /* Pitch  */
            if (fabsf(fc_target.target_pitch) > DEADZONE) {
                fc_target.target_pitch *= RETURN_RATE;
                if (fabsf(fc_target.target_pitch) < DEADZONE) {
                    fc_target.target_pitch = 0.0f;
                }
            }

            /* Yaw */
            if (fabsf(fc_target.target_yaw_rate) > 1.0f) {
                fc_target.target_yaw_rate *= RETURN_RATE;
                if (fabsf(fc_target.target_yaw_rate) < 1.0f) {
                    fc_target.target_yaw_rate = 0.0f;
                }
            }

            /* ★ 无指令超时时逐步衰减各轴目标（由fc_inject_command负责积分清零）★ */
            /* 偏航角度积分衰减：无磁力计，缓慢衰减保留抗漂移能力 */
            if (fabsf(fc_target.target_yaw_rate) < 1.0f) {
                if (fabsf(pid[YAW_ANGLE].integral) > 0.5f) {
                    pid[YAW_ANGLE].integral *= 0.90f;
                }
            }

            static uint32_t center_print_tick = 0;
            if (fc_tick - center_print_tick >= 5000) {
                center_print_tick = fc_tick;
            }
        }


        /*   Angle   */
        static uint32_t diag_tick = 0;
        if (fc_tick - diag_tick >= 2000) {
            /* att.roll */
            int a_int  = (int)att.roll;
            int a_frac = abs((int)(att.roll * 100) % 100);
            /* target */
            int t_int  = (int)pid[ROL_ANGLE].target;
            int t_frac = abs((int)(pid[ROL_ANGLE].target * 100) % 100);
            /* error */
            int e_int  = (int)pid[ROL_ANGLE].error;
            int e_frac = abs((int)(pid[ROL_ANGLE].error * 100) % 100);
            /* integral integral  integrate*/
            int i_int  = (int)pid[ROL_ANGLE].integral;
            int i_frac = abs((int)(pid[ROL_ANGLE].integral * 100) % 100);
            /* TD_x2 */
            int td_int  = (int)pid[ROL_ANGLE].TD_x2;
            int td_frac = abs((int)(pid[ROL_ANGLE].TD_x2 * 100) % 100);
            /* derivative */
            int d_int  = (int)pid[ROL_ANGLE].derivative;
            int d_frac = abs((int)(pid[ROL_ANGLE].derivative * 100) % 100);
            /* output */
            int o_int  = (int)pid[ROL_ANGLE].output;
            int o_frac = abs((int)(pid[ROL_ANGLE].output * 100) % 100);

            rt_kprintf("[DIAG] att_roll=%d.%02d target=%d.%02d err=%d.%02d integ=%d.%02d TD_x2=%d.%02d deriv=%d.%02d out=%d.%02d\n",
                       a_int, a_frac, t_int, t_frac,
                       e_int, e_frac, i_int, i_frac,
                       td_int, td_frac, d_int, d_frac,
                       o_int, o_frac);

            rt_kprintf("[DIAG] rate_tgt=%d rate_err=%d rate_out=%d\n",
                       (int)(pid[ROL_RATE].target*10),
                       (int)(pid[ROL_RATE].error*10),
                       (int)(pid[ROL_RATE].output));
            diag_tick = fc_tick;
        }
        /* ==========  ========== */
        /*  A */
        float corrected_roll  = att.roll;
        float corrected_pitch = att.pitch;
        if (fabsf(fc_target.roll_bias) > 0.5f) {  /* bias */
            corrected_roll  = att.roll  - fc_target.roll_bias;
            corrected_pitch = att.pitch - fc_target.pitch_bias;
        }
        /*  BIAS10 */
        static uint32_t bias_check_tick = 0;
        if (fc_tick - bias_check_tick >= 5000) {  // 5000/500 = 10
            rt_kprintf("[BIAS_CHECK] raw_R=%d.%02d bias_R=%d.%02d corr_R=%d.%02d | raw_P=%d.%02d bias_P=%d.%02d corr_P=%d.%02d\n",
                       (int)(att.roll*100)/100, (int)(fabsf(att.roll*100))%100,
                       (int)(fc_target.roll_bias*100)/100, (int)(fabsf(fc_target.roll_bias*100))%100,
                       (int)(corrected_roll*100)/100, (int)(fabsf(corrected_roll*100))%100,
                       (int)(att.pitch*100)/100, (int)(fabsf(att.pitch*100))%100,
                       (int)(fc_target.pitch_bias*100)/100, (int)(fabsf(fc_target.pitch_bias*100))%100,
                       (int)(corrected_pitch*100)/100, (int)(fabsf(corrected_pitch*100))%100);
            bias_check_tick = fc_tick;
        }
        pid_angle_updata(&pid[ROL_ANGLE],
                         fc_target.target_roll,      // 0
                         corrected_roll,              //  
                         imu_gyro.x);

        pid_angle_updata(&pid[PIT_ANGLE],
                         fc_target.target_pitch,      // 0
                         corrected_pitch,             //  
                        imu_gyro.y);

        /* ===== PID===== */
        static uint32_t integ_clean_tick = 0;
        if (fabsf(fc_target.target_roll) < 0.1f &&
            fabsf(fc_target.target_pitch) < 0.1f) {

            float roll_err = fabsf(pid[ROL_ANGLE].error);
            float pitch_err = fabsf(pid[PIT_ANGLE].error);

            /* Roll */
            if (roll_err < 2.0f && fabsf(pid[ROL_ANGLE].integral) > 0.5f) {
                pid[ROL_ANGLE].integral *= 0.90f;  /* 10% */
                if (fc_tick - integ_clean_tick >= 2000) {
                    int i_int  = (int)pid[ROL_ANGLE].integral;
                    int i_frac = abs((int)(pid[ROL_ANGLE].integral * 100) % 100);
                    rt_kprintf("[INTG_CLEAN] R_integ=%d.%02d (decay 10%%)\n",
                               i_int, i_frac);
                    integ_clean_tick = fc_tick;
                }
            }
            if (pitch_err < 2.0f && fabsf(pid[PIT_ANGLE].integral) > 0.5f) {
                pid[PIT_ANGLE].integral *= 0.90f;  /* 10% */
            }
        }
        /* =====  ===== */

    /* Yaw - 含漂移跟踪 */
    if (fabsf(fc_target.target_yaw_rate) < 1.0f) {
        if (pid[YAW_ANGLE].target == 0) {
            /* 首次锁定当前航向 */
            pid[YAW_ANGLE].target = att.yaw;
        } else {
            /* ★ 慢速漂移跟踪：如果变化 <0.5°/s，认为是陀螺漂移，更新目标 ★ */
            float diff = att.yaw - pid[YAW_ANGLE].target;
            if (diff > 180.0f) diff -= 360.0f;
            if (diff < -180.0f) diff += 360.0f;
            if (fabsf(diff) < 0.5f) {
                pid[YAW_ANGLE].target = att.yaw;  /* 吸收缓慢漂移 */
            }
        }
        pid_yaw_updata(&pid[YAW_ANGLE], att.yaw);
    } else {
        pid[YAW_ANGLE].output = fc_target.target_yaw_rate;
        pid[YAW_ANGLE].target = 0;
    }


    /* ==========  ========== */
    float target_rate_x = pid[ROL_ANGLE].output;
    float target_rate_y = pid[PIT_ANGLE].output;
    float target_rate_z = pid[YAW_ANGLE].output;



    /* Rate - Plans A+B+C */
    pid_rate_updata(&pid[ROL_RATE], target_rate_x, imu_gyro.x);
    pid_rate_updata(&pid[PIT_RATE], target_rate_y, imu_gyro.y);
    pid_rate_updata(&pid[YAW_RATE], target_rate_z, imu_gyro.z);




    /*  PID  */
    static uint32_t pid_debug_tick = 0;
    if (fc_tick - pid_debug_tick >= 2000) {
        /*  %f  */
        rt_kprintf("[PID] ROL_A: e=%d.%02d out=%d.%02d | ROL_R: e=%d.%02d out=%d.%02d\n",
                   (int)pid[ROL_ANGLE].error,
                   (int)(fabsf(pid[ROL_ANGLE].error) * 100) % 100,
                   (int)pid[ROL_ANGLE].output,
                   (int)(fabsf(pid[ROL_ANGLE].output) * 100) % 100,
                   (int)pid[ROL_RATE].error,
                   (int)(fabsf(pid[ROL_RATE].error) * 100) % 100,
                   (int)pid[ROL_RATE].output,
                   (int)(fabsf(pid[ROL_RATE].output) * 100) % 100);
        pid_debug_tick = fc_tick;
    }

}

/* ===== 倾斜保护（任何状态≥15°立即急停） ===== */
#define TILT_PROTECT_DEG    35.0f
static void fc_safety_check(void)
{
    attitude_t att = get_ahrs_eulerAngles();

    if (arming_state == MOTOR_STATE_ACTIVE || arming_state == MOTOR_STATE_IDLE) {
        if (fabsf(att.roll) > TILT_PROTECT_DEG ||
            fabsf(att.pitch) > TILT_PROTECT_DEG) {
            rt_kprintf("SAFETY: Tilt >%.0f°! roll=%.1f pitch=%.1f -> EMERGENCY\n",
                       TILT_PROTECT_DEG, att.roll, att.pitch);
            fc_target.emergency_stop = true;
            fc_target.target_throttle = 0;
        }
    }
}

/* ===== 直通测试模式（跳过PID，直接验证混控公式） ===== */
bool  mix_test_mode = false;
#define MIX_TEST_SCALE  6.0f    /* 1°指令 → 6个单位混控输出 */

/* ===== 电机输出（带油门软启动） ===== */
static void fc_motor_output(void)
{
    float roll_out, pitch_out, yaw_out;

    /* ---- 油门软启动：平滑增加，防止突然加速 ---- */
    float target_thr = (float)fc_target.target_throttle;

    /* 软启动：限制油门上升速率（8单位/周期，约2000/秒） */
    if (target_thr > ramped_throttle) {
        ramped_throttle += 8.0f;
        if (ramped_throttle > target_thr) ramped_throttle = target_thr;
    } else {
        ramped_throttle = target_thr;
    }

    /* ---- 输出计算 ---- */
    if (arming_state == MOTOR_STATE_OFF) {
        motor_set_state(MOTOR_STATE_OFF);
        return;
    } else if (arming_state == MOTOR_STATE_IDLE) {
        motor_set_state(MOTOR_STATE_IDLE);
        return;
    } else if (arming_state != MOTOR_STATE_ACTIVE) {
        roll_out  = 0.0f;
        pitch_out = 0.0f;
        yaw_out   = 0.0f;
        ramped_throttle = 0.0f;
    } else if (mix_test_mode) {
        /* ★ 直通测试模式：指令直接进混控，跳过PID ★ */
        roll_out  = fc_target.target_roll * MIX_TEST_SCALE;
        pitch_out = fc_target.target_pitch * MIX_TEST_SCALE;
        yaw_out   = fc_target.target_yaw_rate * MIX_TEST_SCALE;
        roll_out  = limit(roll_out, -50, 50);
        pitch_out = limit(pitch_out, -50, 50);
        yaw_out   = limit(yaw_out, -50, 50);
    } else {
        roll_out  = pid[ROL_RATE].output;
        pitch_out = pid[PIT_RATE].output;
        yaw_out   = pid[YAW_RATE].output;

        roll_out  = limit(roll_out, -50, 50);
        pitch_out = limit(pitch_out, -50, 50);
        yaw_out   = limit(yaw_out, -50, 50);
    }

    /* ★ 输出死区：微小修正不传到电机，消除振动循环 ★ */
    if (fabsf(roll_out) < 4.0f) roll_out = 0.0f;
    if (fabsf(pitch_out) < 4.0f) pitch_out = 0.0f;
    if (fabsf(yaw_out) < 4.0f) yaw_out = 0.0f;

    /* ★ 低油门时减弱姿态修正（平滑介入，避免突变）★ */
    if (ramped_throttle < 10.0f) {
        float scale = ramped_throttle / 10.0f;  /* 0~1 线性渐变 */
        roll_out  *= scale;
        pitch_out *= scale;
        yaw_out   *= scale;
    }

    /* 日志打印（每秒2次） */
    static uint32_t log_tick = 0;
    if (fc_tick - log_tick >= 500) {
        attitude_t att = get_ahrs_eulerAngles();
        int m1_us = (int)(current_pulse_ns[0] / 1000);
        int m2_us = (int)(current_pulse_ns[1] / 1000);
        int m3_us = (int)(current_pulse_ns[2] / 1000);
        int m4_us = (int)(current_pulse_ns[3] / 1000);
        rt_kprintf("[TEST] M1=%4d M2=%4d M3=%4d M4=%4d | R=%d.%02d P=%d.%02d | thr=%3d\n",
                   m1_us, m2_us, m3_us, m4_us,
                   (int)(att.roll * 100) / 100, (int)(fabsf(att.roll * 100)) % 100,
                   (int)(att.pitch * 100) / 100, (int)(fabsf(att.pitch * 100)) % 100,
                   (int)ramped_throttle);
        log_tick = fc_tick;
    }

    motor_mix_output(ramped_throttle, roll_out, pitch_out, yaw_out);
}


/* ===== PID ===== */
static void pid_params_init(void)
{
    /* Roll/Pitch 角度环 */
    pidInit(&pid[ROL_ANGLE], 5.8f, 0.01f, 0.0f, 30, 20, 50, 0.002f, false, 20.0f);
    pidInit(&pid[PIT_ANGLE], 5.8f, 0.01f, 0.0f, 30, 20, 50, 0.002f, false, 20.0f);

    /* Yaw 角度环 */
    pidInit(&pid[YAW_ANGLE], 6.0f, 0.01f, 0.0f, 180, 10, 100, 0.002f, false, 15.0f);

    /* Roll/Pitch 速率环 */
    pidInit(&pid[ROL_RATE],  0.8f, 0.02f, 0.0f, 500, 200, 80,  0.002f, false, 20.0f);
    pidInit(&pid[PIT_RATE],  0.8f, 0.02f, 0.0f, 500, 200, 80,  0.002f, false, 20.0f);

    /* Yaw 速率环 */
    pidInit(&pid[YAW_RATE],  1.2f, 0.02f, 0.0f, 500, 200, 150, 0.002f, false, 15.0f);

    LOG_I("PID parameters initialized");
}



/* =====  ===== */
attitude_t fc_get_attitude(void)
{
    return get_ahrs_eulerAngles();
}


/* =====  ===== */
int flight_controller_start(void)
{
    if (motor_init_all() != RT_EOK) {
        LOG_E("Motor init failed!");
        return RT_ERROR;
    }

    if (imu_adapter_init() != RT_EOK) {
        LOG_E("ICM20608 init failed!");
        return RT_ERROR;
    }

    imu_calibrate(2000);

    pid_params_init();

    fc_thread = rt_thread_create("flight.ctrl",
                                 fc_thread_entry,
                                 RT_NULL,
                                 4096,
                                 20, 10);

    if (!fc_thread) {
        LOG_E("Failed to create flight controller thread!");
        return RT_ERROR;
    }

    rt_thread_startup(fc_thread);
    LOG_I("Flight controller started.");
    return RT_EOK;
}

/* =====  ===== */
void fc_set_alt_hold(bool enable)
{
    alt_hold_enabled = enable;
    if (enable) {
        target_altitude = spl06_get_filtered_altitude();  /*    */
        rt_kprintf("Altitude hold ENABLED, target=%.2fm\n", target_altitude);
    } else {
        LOG_I("Altitude hold DISABLED");
    }
}

bool fc_get_alt_hold_status(void)
{
    return alt_hold_enabled;
}

void fc_set_target_altitude(float alt_m)
{
    target_altitude = alt_m;
    rt_kprintf("Target altitude set to %.2fm\n", target_altitude);
}


static void fc_altitude_hold(void)
{
    if (!alt_hold_enabled) return;

    float estimated_alt = spl06_get_filtered_altitude();
    float target_vel = pid_pos_updata(&pid_alt, target_altitude, estimated_alt);

    if (target_vel > 5.0f) target_vel = 5.0f;
    if (target_vel < -5.0f) target_vel = -5.0f;

    float estimated_vel = spl06_get_vertical_velocity();
    float throttle_adj = pid_rate_updata(&pid_vel, target_vel, estimated_vel);

    fc_target.target_throttle += (int)throttle_adj;
    if (fc_target.target_throttle > 1000) fc_target.target_throttle = 1000;
    if (fc_target.target_throttle < 0) fc_target.target_throttle = 0;
}
