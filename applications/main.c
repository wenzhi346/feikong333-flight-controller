/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2024-xx-xx     FeiKong      Initial version for FeiKong333 drone
 */

#include <rtthread.h>
#include <rthw.h>
#include <rtdevice.h>
#include <board.h>
#include <msh.h>

/* 网络相关 */
#include <sys/socket.h>
#include "netdb.h"
#include <wlan_mgnt.h>
#include <wlan_prot.h>
#include <wlan_cfg.h>
#include <string.h>
#include <sys/time.h>
#include <netdev.h>
#include "flight_control/command_parser.h"  // ✅ 正确




/* 项目模块 */
#include "my_config.h"
#include "algorithm/CL_ist8310.h"
#include "algorithm/CL_spl06.h"

/* ====== 诊断开关 ====== */
#define SKIP_FLIGHT_CONTROLLER   0   /* 1=跳过飞控(只跑WiFi), 0=启动完整飞控 */

#if (SKIP_FLIGHT_CONTROLLER == 0)
#include "flight_control/filght_controller.h"
#include "flight_control/motor_driver.h"
#include "comm/comm_interface.h"
#endif

#define DBG_TAG "main"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>
/* 磁力计健康状态：0=故障/未初始化 1=正常 */
rt_uint8_t Mag_Health = 0;

char g_last_cmd[64] = {0};
rt_bool_t g_has_new_cmd = RT_FALSE;

/* ======================== 函数声明 ======================== */
static void led_init(void);
static void led_blink(rt_uint8_t pin, int count, int delay_ms);
static void i2c2_init_pb10_pb11(void);

#include <rtthread.h>
#include <rtdevice.h>

#define SCAN_I2C_BUS_NAME  "i2c2"

void scan_i2c_devices(void)
{
    struct rt_i2c_bus_device *bus;
    rt_uint8_t dummy = 0;

    rt_kprintf("\n============================================\n");
    rt_kprintf("Scanning I2C bus: %s\n", SCAN_I2C_BUS_NAME);
    rt_kprintf("============================================\n");

    /* 查找I2C总线设备 */
    bus = (struct rt_i2c_bus_device *)rt_device_find(SCAN_I2C_BUS_NAME);
    if (!bus) {
        rt_kprintf("ERROR: Cannot find I2C bus %s\n", SCAN_I2C_BUS_NAME);
        return;
    }

    rt_kprintf("Scanning all 7-bit addresses (0x08-0x77)...\n\n");

    int found_count = 0;
    /* 扫描所有7位I2C地址（0x08-0x77是有效范围）*/
    for (int addr = 0x08; addr <= 0x77; addr++) {
        struct rt_i2c_msg msg;

        msg.addr = addr;          // 7位地址
        msg.flags = RT_I2C_WR;    // 写操作
        msg.buf = &dummy;         // 虚拟数据
        msg.len = 0;             // 长度为0，只发送地址

        /* 尝试发送设备地址，如果返回1说明有设备响应 */
        if (rt_i2c_transfer(bus, &msg, 1) == 1) {
            rt_kprintf("Found device at 7-bit addr: 0x%02X ", addr);
            rt_kprintf("(8-bit write: 0x%02X, read: 0x%02X)\n",
                       (addr << 1), (addr << 1) | 1);
            found_count++;
        }

        /* 稍微延时，避免扫描太快 */
        rt_thread_mdelay(1);
    }

    rt_kprintf("\n============================================\n");
    rt_kprintf("Scan complete. Found %d device(s).\n", found_count);
    rt_kprintf("============================================\n\n");
}

/* 测试0x1E设备的ID寄存器 */
static void test_mag_id(void)
{
    struct rt_i2c_bus_device *bus = rt_i2c_bus_device_find("i2c2");
    if (!bus) {
        rt_kprintf("[TEST] Cannot find i2c2 bus!\n");
        return;
    }

    /* 尝试读取不同磁力计芯片的ID寄存器 */
    rt_uint8_t reg, id[3];

    /* 测试1：HMC5883L (地址0x1E) */
    reg = 0x0A;  /* HMC5883L的ID寄存器A */
    if (rt_i2c_master_send(bus, 0x1E, RT_I2C_WR, &reg, 1) == 1 &&
        rt_i2c_master_recv(bus, 0x1E, RT_I2C_RD, id, 3) == 3) {
        rt_kprintf("[TEST] HMC5883L ID: %c%c%c\n", id[0], id[1], id[2]);
        if (id[0]=='H' && id[1]=='4' && id[2]=='3') {
            rt_kprintf("[TEST] ★ This is HMC5883L! ★\n");
            return;
        }
    }

    /* 测试2：QMC5883 (地址0x1E) */
    reg = 0x0D;  /* QMC5883的芯片ID寄存器 */
    if (rt_i2c_master_send(bus, 0x1E, RT_I2C_WR, &reg, 1) == 1 &&
        rt_i2c_master_recv(bus, 0x1E, RT_I2C_RD, id, 1) == 1) {
        rt_kprintf("[TEST] QMC5883 ChipID: 0x%02X\n", id[0]);
        if (id[0] == 0xFF) {
            rt_kprintf("[TEST] ★ This is QMC5883! ★\n");
            return;
        }
    }

    rt_kprintf("[TEST] Unknown device at 0x1E!\n");
}






/* ======================== LED ======================== */
static void led_init(void)
{
    rt_pin_mode(PIN_LED1, PIN_MODE_OUTPUT);
    rt_pin_write(PIN_LED1, PIN_HIGH);
    rt_pin_mode(PIN_LED2, PIN_MODE_OUTPUT);
    rt_pin_write(PIN_LED2, PIN_HIGH);
}

static void led_blink(rt_uint8_t pin, int count, int delay_ms)
{
    for (int i = 0; i < count; i++) {
        rt_pin_write(pin, PIN_LOW);
        rt_thread_mdelay(delay_ms);
        rt_pin_write(pin, PIN_HIGH);
        rt_thread_mdelay(delay_ms);
    }
}

/* ======================== I2C2引脚配置 ======================== */
static void i2c2_init_pb10_pb11(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* 使能GPIOB和I2C2时钟 */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C2_CLK_ENABLE();

    /* 先读取PB10/PB11的当前配置，打印出来（调试用）*/
    uint32_t moder = GPIOB->MODER;
    uint32_t afr1 = GPIOB->AFR[1];  /* PB8-PB15 */

    rt_kprintf("[I2C] Before config: MODER=0x%08X, AFR[1]=0x%08X\n",
               moder, afr1);

    /* 配置PB10=SCL, PB11=SDA为I2C2功能（AF4）*/
    GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;   /* 开漏输出，I2C必需 */
    GPIO_InitStruct.Pull = GPIO_NOPULL;       /* 外部上拉电阻提供上拉 */
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C2;  /* I2C2的复用功能是AF4 */
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* 再次读取配置，确认修改成功 */
    moder = GPIOB->MODER;
    afr1 = GPIOB->AFR[1];

    rt_kprintf("[I2C] After config: MODER=0x%08X, AFR[1]=0x%08X\n",
               moder, afr1);
    rt_kprintf("[I2C] I2C2 pins configured: PB10=SCL, PB11=SDA\n");
}





/* ======================== WiFi/TCP 全局变量 ======================== */
static struct rt_semaphore net_ready_sem;
static struct rt_semaphore scan_done_sem;
static struct rt_semaphore disconnect_sem;
static rt_thread_t tcp_thread = RT_NULL;
static volatile bool wifi_connected = false;
static struct rt_semaphore tcp_exit_sem;

/* 全局TCP socket，供main循环发送状态到UI地面站 */
int g_tcp_sock = -1;

/* TCP发送封装 - 消除sal_sendto参数警告 */
static inline int tcp_send(const char *data, int len)
{
    if (g_tcp_sock < 0) return -1;
    return sal_sendto(g_tcp_sock, data, (size_t)len, 0, NULL, 0);
}

/* 函数声明 */
static void tcp_thread_entry(void *parameter);
static void wifi_thread_entry(void *parameter);
static void print_wlan_info(struct rt_wlan_info *info, int index);
void wlan_scan_report_handler(int event, struct rt_wlan_buff *buff, void *parameter);
void wlan_scan_done_handler(int event, struct rt_wlan_buff *buff, void *parameter);
void wlan_ready_handler(int event, struct rt_wlan_buff *buff, void *parameter);
void wlan_disconnect_handler(int event, struct rt_wlan_buff *buff, void *parameter);

/* ======================== WLAN事件回调 ======================== */
static int scan_count = 0;

static void print_wlan_info(struct rt_wlan_info *info, int index)
{
    return;
//    char *security;
//    if (index == 0) {
//        rt_kprintf("             SSID                      MAC            security    rssi chn Mbps\n");
//        rt_kprintf("------------------------------- -----------------  -------------- ---- --- ----\n");
//    }
//    rt_kprintf("%-32.32s", &(info->ssid.val[0]));
//    rt_kprintf("%02x:%02x:%02x:%02x:%02x:%02x  ",
//               info->bssid[0], info->bssid[1], info->bssid[2],
//               info->bssid[3], info->bssid[4], info->bssid[5]);
//    switch (info->security) {
//        case SECURITY_OPEN:          security = "OPEN";          break;
//        case SECURITY_WEP_PSK:       security = "WEP_PSK";       break;
//        case SECURITY_WEP_SHARED:    security = "WEP_SHARED";    break;
//        case SECURITY_WPA_TKIP_PSK:  security = "WPA_TKIP_PSK";  break;
//        case SECURITY_WPA_AES_PSK:   security = "WPA_AES_PSK";   break;
//        case SECURITY_WPA2_AES_PSK:  security = "WPA2_AES_PSK";  break;
//        case SECURITY_WPA2_TKIP_PSK: security = "WPA2_TKIP_PSK"; break;
//        case SECURITY_WPA2_MIXED_PSK:security = "WPA2_MIXED_PSK";break;
//        default:                     security = "UNKNOWN";        break;
//    }
//    rt_kprintf("%-14.14s ", security);
//    rt_kprintf("%-4d ", info->rssi);
//    rt_kprintf("%3d ", info->channel);
//    rt_kprintf("%4d\n", info->datarate / 1000000);
}

void wlan_scan_report_handler(int event, struct rt_wlan_buff *buff, void *parameter)
{
    struct rt_wlan_info *info = (struct rt_wlan_info *)buff->data;
    print_wlan_info(info, scan_count++);
}

void wlan_scan_done_handler(int event, struct rt_wlan_buff *buff, void *parameter)
{
    rt_sem_release(&scan_done_sem);
}

void wlan_ready_handler(int event, struct rt_wlan_buff *buff, void *parameter)
{
    LOG_I("Network connected and ready!");
    rt_sem_release(&net_ready_sem);
}

void wlan_disconnect_handler(int event, struct rt_wlan_buff *buff, void *parameter)
{
    LOG_W("WiFi disconnected!");
    wifi_connected = false;
    rt_sem_release(&disconnect_sem);
}

/* ======================== TCP状态上报 ======================== */
/**
 * @brief 发送当前飞控状态到TCP(UI地面站)
 * 格式与UI的_parse_line解析器完全匹配:
 *   [STATUS] WiFi=xx Motors=xx Thr=xx
 *   [PWM] M1=xx M2=xx M3=xx M4=xx
 *   [IMU] Roll=xx Pitch=xx Yaw=xx
 *   [BARO] P=xx T=xx Alt=xx
 */
static void send_status_report(void)
{
    if (g_tcp_sock < 0) return;

    char buf[196];
    int n;

#if (SKIP_FLIGHT_CONTROLLER == 0)
    MotorState_e motor_state = motor_get_state();
    fc_target_t target = cmd_get_target();
    attitude_t att = fc_get_attitude();

    /* [STATUS] 行 */
    n = rt_snprintf(buf, sizeof(buf),
        "[STATUS] WiFi=%s Motors=%s Thr=%d\n",
        wifi_connected ? "ON" : "OFF",
        (motor_state == MOTOR_STATE_OFF)  ? "OFF" :
        (motor_state == MOTOR_STATE_IDLE) ? "IDLE" : "ACTIVE",
        (int)target.target_throttle);
    if (n > 0) tcp_send(buf, n);

    /* [PWM] 行 */
    extern uint32_t current_pulse_ns[];
    n = rt_snprintf(buf, sizeof(buf),
        "[PWM] M1=%lu M2=%lu M3=%lu M4=%lu\n",
        current_pulse_ns[0] / 1000, current_pulse_ns[1] / 1000,
        current_pulse_ns[2] / 1000, current_pulse_ns[3] / 1000);
    if (n > 0) tcp_send(buf, n);

    /* [IMU] 行 - 使用整数打印避免%f不支持问题 */
    {
        int r_i = (int)att.roll;
        int r_f = abs((int)(att.roll * 100) % 100);
        int p_i = (int)att.pitch;
        int p_f = abs((int)(att.pitch * 100) % 100);
        int y_i = (int)att.yaw;
        int y_f = abs((int)(att.yaw * 100) % 100);
        n = rt_snprintf(buf, sizeof(buf),
            "[IMU] Roll=%d.%02d Pitch=%d.%02d Yaw=%d.%02d\n",
            r_i, r_f, p_i, p_f, y_i, y_f);
        if (n > 0) tcp_send(buf, n);
    }

#if USE_SPL06_BARO
    /* [BARO] 行 */
    spl06_update();
    {
        int p_i = (int)alt.baro[0];
        int p_f = abs((int)(alt.baro[0] * 100) % 100);
        int t_i = (int)alt.temperature;
        int t_f = abs((int)(alt.temperature * 10) % 10);
        int a_i = (int)alt.altitude;
        int a_f = abs((int)(alt.altitude * 100) % 100);
        n = rt_snprintf(buf, sizeof(buf),
            "[BARO] P=%d.%02dhPa T=%d.%01dC Alt=%d.%02dm\n",
            p_i, p_f, t_i, t_f, a_i, a_f);
        if (n > 0) tcp_send(buf, n);
    }
#endif

#if USE_IST8310_MAG
    /* [MAG] 行 */
    {
        float mag_data[3] = {0};
        if (ist8310_read_mag(mag_data) == RT_EOK) {
            int mx_i = (int)mag_data[0];
            int mx_f = abs((int)(mag_data[0] * 10) % 10);
            int my_i = (int)mag_data[1];
            int my_f = abs((int)(mag_data[1] * 10) % 10);
            int mz_i = (int)mag_data[2];
            int mz_f = abs((int)(mag_data[2] * 10) % 10);
            n = rt_snprintf(buf, sizeof(buf),
                "[MAG] X=%d.%01d Y=%d.%01d Z=%d.%01d uT\n",
                mx_i, mx_f, my_i, my_f, mz_i, mz_f);
            if (n > 0) tcp_send(buf, n);
        }
    }
#endif

#else
    /* 诊断模式：仅发送WiFi状态 */
    n = rt_snprintf(buf, sizeof(buf),
        "[STATUS] WiFi=%s Motors=OFF Thr=0\n",
        wifi_connected ? "ON" : "OFF");
    if (n > 0) tcp_send(buf, n);
#endif
}

/* ======================== TCP客户端线程 ======================== */
static void tcp_thread_entry(void *parameter)
{
    int bytes_received;
    char *recv_data = rt_malloc(TCP_BUFSZ);
    if (!recv_data) {
        LOG_E("TCP: No memory!");
        goto __exit;
    }

    g_tcp_sock = socket(AF_INET, SOCK_STREAM, 0);
    if (g_tcp_sock == -1) {
        LOG_E("TCP: Socket create failed!");
        goto __exit;
    }

    /* 解析服务器地址 */
    struct hostent *host = gethostbyname(SERVER_IP);
    if (!host) {
        LOG_E("TCP: DNS resolve failed for %s", SERVER_IP);
        closesocket(g_tcp_sock);
        g_tcp_sock = -1;
        goto __exit;
    }

    struct sockaddr_in server_addr;
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(SERVER_PORT);
    server_addr.sin_addr = *((struct in_addr *)host->h_addr);
    rt_memset(&server_addr.sin_zero, 0, sizeof(server_addr.sin_zero));

    /* 连接服务器 */
    if (connect(g_tcp_sock, (struct sockaddr *)&server_addr, sizeof(server_addr)) == -1) {
        LOG_E("TCP: Connect to %s:%d FAILED!", SERVER_IP, SERVER_PORT);
        closesocket(g_tcp_sock);
        g_tcp_sock = -1;
        goto __exit;
    }
    LOG_I("TCP: Connected to %s:%d OK!", SERVER_IP, SERVER_PORT);
    wifi_connected = true;

    /* 绿色LED常亮表示TCP已连接 */
    rt_pin_write(PIN_LED1, PIN_LOW);

    /* 设置接收超时 */
    {
        struct timeval tv;
        tv.tv_sec = TCP_RECV_TIMEOUT_S;
        tv.tv_usec = 0;
        setsockopt(g_tcp_sock, SOL_SOCKET, SO_RCVTIMEO, (const void *)&tv, sizeof(tv));
    }

    /* 主通信循环 */
    while (1) {
        bytes_received = recv(g_tcp_sock, recv_data, TCP_BUFSZ - 1, 0);

        if (bytes_received > 0) {
            recv_data[bytes_received] = '\0';
            if (bytes_received > 0 && recv_data[bytes_received - 1] == '\n')
                recv_data[bytes_received - 1] = '\0';

            rt_kprintf("[TCP] Received: '%s'\n", recv_data);
            rt_snprintf(g_last_cmd, sizeof(g_last_cmd), "%s", recv_data);
            g_has_new_cmd = RT_TRUE;

            /* ===== 解析指令 ===== */
            float param = DEFAULT_THROTTLE_STEP;
            CmdCode_e cmd = recv_data[0];
            if (bytes_received > 2 && recv_data[1] == ',') {
                param = (float)atoi(&recv_data[2]);
                if (param <= 0) param = DEFAULT_THROTTLE_STEP;
            }

            /* 's' 指令直接回复状态，不经过飞控 */
            if (cmd == 's' || cmd == 'S') {
                send_status_report();
            } else {
#if (SKIP_FLIGHT_CONTROLLER == 0)
                fc_inject_command(cmd, param);
#endif
            }

        } else if (bytes_received == 0) {
            LOG_W("TCP: Server closed connection");
            break;
        }

        rt_thread_mdelay(10);
    }

__exit:
    wifi_connected = false;
    rt_pin_write(PIN_LED1, PIN_HIGH);
    if (g_tcp_sock >= 0) closesocket(g_tcp_sock);
    g_tcp_sock = -1;
    if (recv_data) rt_free(recv_data);
    LOG_I("TCP thread exit");
    rt_sem_release(&tcp_exit_sem);
}

/* ======================== WiFi管理线程 ======================== */
static void wifi_thread_entry(void *parameter)
{
    int result;
    struct rt_wlan_info info;

    /* 初始化信号量 */
    rt_sem_init(&scan_done_sem, "scan_done", 0, RT_IPC_FLAG_FIFO);
    rt_sem_init(&net_ready_sem, "net_ready", 0, RT_IPC_FLAG_FIFO);
    rt_sem_init(&disconnect_sem, "discon", 0, RT_IPC_FLAG_FIFO);
    rt_sem_init(&tcp_exit_sem, "tcp_exit", 0, RT_IPC_FLAG_FIFO);

    /* 注册事件回调 */
    rt_wlan_register_event_handler(RT_WLAN_EVT_SCAN_REPORT, wlan_scan_report_handler, &scan_count);
    rt_wlan_register_event_handler(RT_WLAN_EVT_SCAN_DONE, wlan_scan_done_handler, RT_NULL);
    rt_wlan_register_event_handler(RT_WLAN_EVT_STA_CONNECTED, wlan_ready_handler, RT_NULL);
    rt_wlan_register_event_handler(RT_WLAN_EVT_STA_DISCONNECTED, wlan_disconnect_handler, RT_NULL);

    LOG_I("WiFi thread started, target AP: %s", WLAN_SSID);

    while (1) {
        rt_thread_mdelay(500);

//        LOG_D("Scanning WiFi...");

        result = rt_wlan_scan();
        if (result != RT_EOK) {
            LOG_E("Scan FAILED! error=%d, retry in 5s...", result);
            rt_thread_mdelay(5000);
            continue;
        }

        /* 等待扫描完成 */
        result = rt_sem_take(&scan_done_sem, rt_tick_from_millisecond(15000));
        if (result != RT_EOK) {
            LOG_W("Scan timeout! retrying...");
            continue;
        }

//        LOG_D("Connecting to %s ...", WLAN_SSID);
        result = rt_wlan_connect(WLAN_SSID, WLAN_PASSWORD);

        if (result == RT_EOK) {
            rt_memset(&info, 0, sizeof(info));
            rt_wlan_get_info(&info);
            LOG_I("Connected! SSID=%s", info.ssid.val);

            /* 等待IP地址 */
            {
                int ip_wait_count = 0;
                int got_ip = 0;

//                LOG_D("Waiting for DHCP IP...");

                for (ip_wait_count = 0; ip_wait_count < 20; ip_wait_count++) {
                    result = rt_sem_take(&net_ready_sem, rt_tick_from_millisecond(1000));
                    if (result == RT_EOK) {
                        LOG_I("Got net_ready signal!");
                        got_ip = 1;
                        break;
                    }

                    struct netdev *dev = netdev_get_by_name("w0");
                    if (dev && dev->ip_addr.addr != 0) {
                        got_ip = 1;
                        break;
                    }

                    LOG_D("Waiting for IP... %d/20s", ip_wait_count + 1);
                }

                if (!got_ip) {
                    LOG_W("Wait IP timeout after 20s! But trying anyway...");
                } else {
                    LOG_I("Networking ready! Got IP.");
                }
            }

            msh_exec("ifconfig", rt_strlen("ifconfig"));

            /* 启动TCP线程 */
            if (tcp_thread != RT_NULL) {
                rt_sem_take(&tcp_exit_sem, RT_WAITING_FOREVER);
                tcp_thread = RT_NULL;
            }
            tcp_thread = rt_thread_create("tcp", tcp_thread_entry, RT_NULL,
                                           4096, 10, 5);
            if (tcp_thread != RT_NULL) {
                rt_thread_startup(tcp_thread);
                LOG_I("TCP thread created OK → Connecting to %s:%d ...", SERVER_IP, SERVER_PORT);
            } else {
                LOG_E("TCP thread create FAILED!");
            }
        } else {
            LOG_E("Connect to %s FAILED! err=%d", WLAN_SSID, result);
        }

        /* 等待断连后重连 */
        rt_sem_take(&disconnect_sem, RT_WAITING_FOREVER);
        LOG_I("Disconnected, reconnecting...");
    }
}

/* ======================== 主函数入口 ======================== */
int main(void)
{
    rt_thread_t wifi_thread;

    /* === 配置I2C2使用PB10/PB11 === */
    i2c2_init_pb10_pb11();
    rt_thread_mdelay(100);  // 等待I2C总线稳定
        scan_i2c_devices();
        test_mag_id();  /* ← 添加这行 */

#if USE_IST8310_MAG
    rt_kprintf("[MAIN] Initializing MMC5983MA magnetometer...\n");
    if (ist8310_init() != RT_EOK) {
        LOG_E("[MAIN] MMC5983MA init FAILED!");
    } else {
        LOG_I("[MAIN] MMC5983MA init SUCCESS!");
    }
#endif


    rt_kprintf("\n");
    rt_kprintf("============================================\n");
    rt_kprintf("  FeiKong333 Drone Flight Controller\n");
    rt_kprintf("  Board : Spark One (STM32F407VET6)\n");
#if (SKIP_FLIGHT_CONTROLLER == 1)
    rt_kprintf("  Mode  : DIAGNOSIS (WiFi Only)\n");
#else
    rt_kprintf("  Mode  : FULL (Flight+WiFi)\n");
#endif
    rt_kprintf("  Build : %s %s\n", __DATE__, __TIME__);
    rt_kprintf("============================================\n\n");

    /* Step 1: LED初始化 + 启动指示 */
    led_init();
    led_blink(PIN_LED1, 3, 200);  /* 绿灯闪3次 = 系统启动 */
    LOG_I("[MAIN] LEDs initialized");

    /* Step 0.5: 扫描I2C总线 */


    /* Step 2: 启动飞控系统 (IMU+AHRS+PID+电机+500Hz主循环) */
#if (SKIP_FLIGHT_CONTROLLER == 1)
    LOG_I("[MAIN] *** DIAGNOSIS MODE: Skipping Flight Controller ***");
#else
#if USE_SPL06_BARO
    LOG_I("[MAIN] Initializing SPL06 barometer (GPIO-SPI)...");
    if (spl06_init() != RT_EOK) {
        LOG_E("[MAIN] SPL06 init FAILED! Check wiring (SCK=PF7,MOSI=PF5,MISO=PF6,CS=PF15)");
        led_blink(PIN_LED2, 5, 200);
    } else {
        LOG_I("[MAIN] SPL06 barometer OK! (chip_id=0x10)");
    }
#endif

    /* Step 2: 启动飞控系统 */
    LOG_I("[MAIN] Starting Flight Controller...");
    if (flight_controller_start() != RT_EOK) {
        LOG_E("[MAIN] Flight Controller start FAILED!");
        led_blink(PIN_LED2, 10, 100);  /* 红灯快闪10次 = 致命错误 */
    } else {
        LOG_I("[MAIN] Flight Controller OK (500Hz loop running)");
        led_blink(PIN_LED1, 1, 300);  /* 绿灯闪1次 = 飞控就绪 */
    }
#endif

    /* Step 3: 创建WiFi管理线程 (扫描→连接→TCP) */
    LOG_I("[MAIN] Starting WiFi/TCP...");
    wifi_thread = rt_thread_create("wifi", wifi_thread_entry, RT_NULL,
                                   8192, 10, 5);
    if (wifi_thread != RT_NULL) {
        rt_thread_startup(wifi_thread);
        LOG_I("[MAIN] WiFi thread started OK");
    } else {
        LOG_E("[MAIN] WiFi thread create FAILED!");
        led_blink(PIN_LED2, 3, 300);
    }

    /* Step 4: Main线程进入心跳监控循环 */
    LOG_I("[MAIN] Entering monitor loop...\n");

    int cnt = 0;

    while (1) {

        cnt++;

        /* 每1秒尝试读取磁力计（调试用）*/
        /* 每1秒尝试读取磁力计 */
        #if USE_IST8310_MAG
        {
            float mag_data[3] = {0};
            rt_err_t ret = ist8310_read_mag(mag_data);

            if (ret == RT_EOK) {
                Mag_Health = 1;
                /* 按照气压计的方式打印磁力计数据 */
                for (int i = 0; i < 3; i++) {
                                int mag_int = (int)mag_data[i];
                                int mag_frac = abs((int)(mag_data[i] * 100) % 100);
                                if (i == 0) rt_kprintf("[MAG] X=");
                                else if (i == 1) rt_kprintf(" Y=");
                                else rt_kprintf(" Z=");
                                rt_kprintf("%d.%02d", mag_int, mag_frac);
                            }
                            rt_kprintf(" μT\n");
            } else {
                Mag_Health = 0;
            }
        }
#endif




        /* 每1秒发送状态到TCP (给UI地面站) */
        send_status_report();

        /* 每10秒打印到串口 (调试用) */
        if (cnt % 10 == 0) {
#if (SKIP_FLIGHT_CONTROLLER == 0)
            MotorState_e motor_state = motor_get_state();
            fc_target_t target = cmd_get_target();
            rt_kprintf("[STATUS] t=%ds | WiFi=%s | Motors=%s | Thr=%d\n",
                       cnt, wifi_connected ? "ON" : "OFF",
                       (motor_state == MOTOR_STATE_OFF) ? "OFF" :
                       (motor_state == MOTOR_STATE_IDLE) ? "IDLE" : "ACTIVE",
                       (int)target.target_throttle);
            extern uint32_t current_pulse_ns[];
            rt_kprintf("[PWM] M1=%luus M2=%luus M3=%luus M4=%luus\n",
                       current_pulse_ns[0]/1000, current_pulse_ns[1]/1000,
                       current_pulse_ns[2]/1000, current_pulse_ns[3]/1000);
            if (g_has_new_cmd) {
                rt_kprintf("[LAST CMD] %s\n", g_last_cmd);
                g_has_new_cmd = RT_FALSE;
            }
            attitude_t att = fc_get_attitude();
            int r_i = (int)att.roll; int r_f = abs((int)(att.roll * 100) % 100);
            int p_i = (int)att.pitch; int p_f = abs((int)(att.pitch * 100) % 100);
            int y_i = (int)att.yaw; int y_f = abs((int)(att.yaw * 100) % 100);
            rt_kprintf("[IMU] Roll=%d.%02d Pitch=%d.%02d Yaw=%d.%02d\n",
                       r_i, r_f, p_i, p_f, y_i, y_f);
#else
            rt_kprintf("[STATUS] t=%ds | WiFi=%s | FC=SKIPPED\n",
                       cnt, wifi_connected ? "ON" : "OFF");
#endif
        }
        rt_thread_mdelay(1000);
    }
    return 0;
}
