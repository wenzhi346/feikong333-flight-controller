/**
 * @file imu_adapter.h
 * @brief ICM20608传感器适配层
 *
 * 将RT-Thread官方icm20608包的API封装成统一接口，
 * 输出ZMO算法库所需的 Vector3f 格式数据。
 */
#ifndef IMU_ADAPTER_H_
#define IMU_ADAPTER_H_


#include "algorithm/CL_Vector.h"

#include <rtthread.h>
#include <stdbool.h>

/**
 * @brief 初始化ICM20608传感器
 * @return RT_EOK成功
 */
int imu_adapter_init(void);

/**
 * @brief 执行传感器零偏标定
 * @param samples 采样次数(建议100~500次)
 * @return RT_EOK成功
 */
int imu_calibrate(int samples);

/**
 * @brief 读取最新的传感器数据
 * @param[out] gyro  输出: 三轴角速度 (°/s)
 * @param[out] acce  输出: 三轴加速度 (g), 已减去1g重力
 * @return RT_EOK成功
 */
int imu_read(Vector3f *gyro, Vector3f *acce);

/**
 * @brief 标定是否完成
 */
bool imu_is_calibrated(void);

#endif /* IMU_ADAPTER_H_ */
