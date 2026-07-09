/**
 * @file my_config.h
 * @brief 星火一号无人机飞控 - 全局配置文件
 * @note  所有硬件引脚、协议、参数集中管理，便于修改和移植
 */

#ifndef MY_CONFIG_H_
#define MY_CONFIG_H_


#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <stdint.h>
#include <stdbool.h>

/* ======================== LED 指示灯 ======================== */
#define PIN_LED1        GET_PIN(F, 11)     /* 绿色LED */
#define PIN_LED2        GET_PIN(F, 12)     /* 红色LED */

/* ======================== ICM20608 (I2C2) ======================== */
#define ICM_I2C_BUS_NAME    "i2c2"         /* icm20608使用的I2C总线 */


/* ======================== IST8310 磁力计 (I2C2) ======================== */
#define USE_IST8310_MAG         0       /* 0=禁用 (校准未完善，暂时不用) */


#define IST8310_I2C_BUS_NAME    "i2c1"  /* IST8310在i2c1总线 (PB6/PB7) */




/* ======================== 电机 PWM 配置 ======================== */
/*
 * 星火一号开发板实际接线:
 *   M1(右前): PA1 → TIM2_CH2  → pwm2 设备, 通道2
 *   M2(左前): PA3 → TIM2_CH4  → pwm2 设备, 通道4
 *   M3(左后): PA2 → TIM2_CH3  → pwm2 设备, 通道3
 *    *   M4(右后): PA6 → TIM3_CH1  → pwm3 设备, 通道1

 */

#define MOTOR_DEV_NAME      "pwm2"         /* TIM2 电机设备名 */
#define MOTOR4_DEV_NAME     "pwm3"         /* TIM8 电机4设备名 (原pwm14已禁用) */

//#define MOTOR1_CH           3              /* TIM2_CH3 = M1 */
//#define MOTOR2_CH           4              /* TIM2_CH4 = M2 */
//#define MOTOR3_CH           2              /* TIM2_CH2 = M3 */
//#define MOTOR4_CH           1              /* TIM14_CH1= M4 */

#define MOTOR1_CH           2              /* PA1 = TIM2_CH2 = M1 右前 */
#define MOTOR2_CH           4              /* PA3 = TIM2_CH4 = M2 左前 */
#define MOTOR3_CH           3              /* PA2 = TIM2_CH3 = M3 左后 */
#define MOTOR4_CH           1              /* PA6 = TIM3_CH1 = M4 右后 */



/* PWM时序参数 (电调标准50Hz) */
#define PWM_PERIOD_NS       20000000UL     /* 周期20ms = 50Hz */
#define PWM_PULSE_MIN_NS    1000000UL      /* 最小脉宽 1000μs (=停止) */
#define PWM_PULSE_MAX_NS    2000000UL      /* 最大脉宽 2000μs (=全油门) */
#define PWM_PULSE_IDLE_NS   1100000UL      /* 怠速脉宽 1100μs (解锁后的怠速值) */
#define PWM_PULSE_ARM_NS    1200000UL      /* 解锁确认后脉宽 1200μs */

/* 油门范围: 对应1000~2000μs的增量值 (单位: μs增量, 即0~1000) */
#define THROTTLE_MIN        0              /* 最小油门增量 */
#define THROTTLE_MAX        1000           /* 最大油门增量 (对应2000μs) */
#define THROTTLE_IDLE       100            /* 怠速油门增量 (对应1100μs) */

/* ======================== TCP/WiFi 通信协议 ======================== */
#define WLAN_SSID           "TP-LINK_1D52"
#define WLAN_PASSWORD       "gaoyakun"
#define SERVER_IP           "192.168.1.103"
#define SERVER_PORT         7788
#define TCP_RECV_TIMEOUT_S  1               /* 接收超时1秒 */
#define TCP_BUFSZ           1024

/*
 * ===== TCP 指令协议定义 =====
 * 格式: ASCII字符串, 以'\n'结尾
 *
 * 指码 | 功能             | 参数格式      | 示例
 * -----|------------------|--------------|------------------
 *  '1'  | 电调上电/解锁    | 无            | "1\n"
 *  '2'  | 上升(增加油门)  | 可选步进值    | "2\n" 或 "2,50\n"
 *  '3'  | 下降(减少油门)  | 可选步进值    | "3\n" 或 "3,50\n"
 *  '4'  | 前进(前倾)      | 可选角度值    | "4\n" 或 "4,10\n"
 *  '5'  | 后退(后倾)      | 可选角度值    | "5\n" 或 "5,10\n"
 *  '6'  | 左移(左倾)      | 可选角度值    | "6\n" 或 "6,10\n"
 *  '7'  | 右移(右倾)      | 可选角度值    | "7\n" 或 "7,10\n"
 *  '8'  | 左旋(逆时针旋转)| 可选角速度    | "8\n" 或 "8,30\n"
 *  '9'  | 右旋(顺时针旋转)| 可选角速度    | "9\n" 或 "9,30\n"
 *  '0'  | 紧急停机(全部归零)| 无          | "0\n"
 *  'r'  | 复位姿态目标(回中)| 无          | "r\n"
 *  's'  | 查询状态(返回JSON)| 无          | "s\n"
 *
 * 注意: 后期如更换通信方式(串口/BLE/LoRa), 只需修改comm_tcp.c,
 *       comm_interface.h中的接口不变!
 */

/* TCP指令码枚举 */
typedef enum {
    CMD_ARM = '1',          /* 电调上电/解锁 */
    CMD_THROTTLE_UP = '2',  /* 上升 */
    CMD_THROTTLE_DOWN = '3',/* 下降 */
    CMD_FORWARD = '4',      /* 前进(俯仰+) */
    CMD_BACKWARD = '5',     /* 后退(俯仰-) */
    CMD_LEFT = '6',         /* 左移(横滚-) */
    CMD_RIGHT = '7',        /* 右移(横滚+) */
    CMD_YAW_LEFT = '8',     /* 左旋(偏航-) */
    CMD_YAW_RIGHT = '9',    /* 右旋(偏航+) */
    CMD_EMERGENCY_STOP='0', /* 紧急停机 */
    CMD_RESET = 'r',       /* 复位姿态 */
    CMD_STATUS = 's',      /* 查询状态 */
    CMD_TOGGLE_ALT_HOLD='a',  /* 切换定高模式 */
    CMD_SET_ALTITUDE='A',     /* 设置目标高度 */
    CMD_CENTER = 'c',         /* 回中(所有目标归零) */
} CmdCode_e;

/* ======================== 飞控参数 ======================== */

/* 控制频率 */
#define FC_LOOP_RATE_HZ     500             /* 主控循环频率(Hz) */
#define FC_LOOP_DT          (1.0f / FC_LOOP_RATE_HZ)  /* 0.002s = 2ms */

/* 安全限制 */
#define MAX_TILT_ANGLE_DEG  30.0f           /* 最大倾斜角 (度) */
#define EMERGENCY_TILT_DEG  45.0f           /* 紧急停机倾角 (度) */
#define MAX_YAW_RATE_DEGS   90.0f           /* 最大偏航角速度 (度/秒) */

/* 指令默认值 (当无参数时的默认变化量) */
#define DEFAULT_THROTTLE_STEP  20.0f        /* 默认油门步进量 (μs增量) */
#define DEFAULT_TILT_ANGLE     5.0f         /* 默认倾斜角度 (度) */
#define DEFAULT_YAW_RATE      20.0f         /* 默认偏航角速度 (度/秒) */

/* 油门平滑参数 */
#define THROTTLE_SMOOTH_RATE  100.0f        /* 油门变化速率 (μs/s) */

/* 解锁条件 */
#define ARM_THRESHOLD_TICKS   250           /* 需要连续250ms安全状态才解锁 (500Hz×0.5s) */

/* ======================== PID 参数索引 (对应ZMO原项目) ======================== */
enum {
    ROL_ANGLE = 0,          /* Roll  角度环 (外环) */
    PIT_ANGLE,              /* Pitch 角度环 (外环) */
    YAW_ANGLE,              /* Yaw   角度环 (外环) */
    ROL_RATE,               /* Roll  角速度环 (内环) */
    PIT_RATE,               /* Pitch 角速度环 (内环) */
    YAW_RATE,               /* Yaw   角速度环 (内环) */
    PID_NUM                 /* PID总数 = 6 */
};





/* ======================== SPL06 气压计 (SPI2) ======================== */
#define USE_SPL06_BARO              1       /* 0=禁用, 1=启用 */
#define SPL06_SPI_DEVICE_NAME       "spl06" /* spl06的SPI设备名 (须与挂载名一致) */

/* ======================== 定高控制参数 ======================== */
#define ALT_HOLD_AVAILABLE   1               /* 1=启用定高模式 */
#define ALT_TARGET_DEFAULT   0.0f            /* 默认目标高度 (m) */
#define ALT_MAX_CLIMB_RATE  2.0f            /* 最大爬升率 (m/s) */
#define ALT_MAX_DESCEND_RATE 1.5f           /* 最大下降率 (m/s) */

/* 高度环 PID (外环) */
#define ALT_PID_KP          0.5f            /* 比例系数 */
#define ALT_PID_KI          0.1f            /* 积分系数 */
#define ALT_PID_KD          0.2f            /* 微分系数 */
#define ALT_PID_E_LIMIT     10.0f           /* 误差限幅 (m) */
#define ALT_PID_I_LIMIT     50.0f           /* 积分限幅 */
#define ALT_PID_OUT_LIMIT   200.0f          /* 输出限幅 (油门单位) */

/* 爬升率 PID (内环) */
#define VEL_PID_KP          0.8f
#define VEL_PID_KI          0.2f
#define VEL_PID_KD          0.1f
#define VEL_PID_E_LIMIT     5.0f            /* 误差限幅 (m/s) */
#define VEL_PID_I_LIMIT     30.0f
#define VEL_PID_OUT_LIMIT   300.0f

/* 互补滤波系数 */
#define ALT_COMP_FILTER_K   0.9f            /* 高度滤波系数 (0~1) */
#define VEL_COMP_FILTER_K   0.95f           /* 速度滤波系数 */



/* ===== 气压计数据结构 (供算法库使用) ===== */
typedef struct {
    float   baro[3];            /* 气压值 (hPa) */
    float   temperature;        /* 温度 (°C) */
    float   altitude;           /* 高度 (m) */
    bool    baro_healthy[3];    /* 健康标志 */
} altimeter_t;

extern altimeter_t alt;         /* 定义在 CL_spl06.c 中 */












#endif /* MY_CONFIG_H_ */
