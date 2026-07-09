/**
 * @file comm_interface.h
 * @brief 通信接口抽象层
 *
 * 设计思想:
 *   飞控模块(comm_user) 只通过本接口收发数据，
 *   不关心底层实现(TCP/UART/BLE/LoRa均可)。
 *   更换通信方式时，只需替换 comm_xxx 的实现。
 */
#ifndef COMM_INTERFACE_H_
#define COMM_INTERFACE_H_

#include <rtthread.h>
#include "my_config.h"

/* ===== 回调函数类型 ===== */
/* 收到指令时的回调 */
typedef void (*on_command_callback)(CmdCode_e cmd, float param);
/* 需要发送数据时的回调 */
typedef int (*send_data_callback)(const char *data, int len);

/* ===== 通信接口函数 (由具体实现提供) ===== */

/**
 * @brief 初始化通信模块
 * @return RT_EOK成功, 其他失败
 */
int  comm_init(void);

/**
 * @brief 启动通信任务 (通常创建线程)
 * @param on_cmd  收到指令时的回调函数指针
 * @param on_send 需要主动发送数据的回调函数指针
 * @return RT_EOK成功
 */
int  comm_start(on_command_callback on_cmd, send_data_callback on_send);

/**
 * @brief 通过通信接口发送数据
 * @param data 数据缓冲区
 * @param len  数据长度
 * @return 发送的字节数
 */
int  comm_send(const char *data, int len);

/**
 * @brief 发送带格式的数据 (类似sprintf)
 */
int  comm_sendf(const char *fmt, ...);

/**
 * @brief 检查通信是否连接
 * @return true=已连接
 */
bool comm_is_connected(void);

/**
 * @brief 获取通信模块运行状态
 */
void comm_status(void);

#endif /* COMM_INTERFACE_H_ */
