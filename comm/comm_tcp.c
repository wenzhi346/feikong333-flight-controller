#include "comm_interface.h"
#include <string.h>
#include <stdarg.h>
#include <stdio.h>

/* 直接包含SAL头文件 */
#include "rt-thread/components/net/sal/include/sal_socket.h"
#include "rt-thread/components/net/sal/include/sal_netdb.h"

#include <wlan_mgnt.h>
#include <wlan_prot.h>
#include <wlan_cfg.h>

#define DBG_TAG "comm.tcp"
#define DBG_LVL DBG_LOG
#include <rtdbg.h>
/* 不再需要wrapper, 直接调用 sal_xxx 函数 */


/* ===== Socket操作封装 (统一调用SAL底层函数) ===== */
static inline int tcp_socket_create(int domain, int type, int protocol)
{
    return sal_socket(domain, type, protocol);
}

static inline int tcp_connect(int fd, const struct sockaddr *addr, socklen_t len)
{
    return sal_connect(fd, addr, len);
}

static inline int tcp_send_data(int fd, const void *buf, size_t len)
{
    return sal_sendto(fd, buf, len, 0, NULL, 0);
}

static inline int tcp_recv_data(int fd, void *buf, size_t len)
{
    return sal_recvfrom(fd, buf, len, 0, NULL, 0);
}

static inline int tcp_close(int fd)
{
    return sal_closesocket(fd);
}


/* ===== 内部变量 ===== */
static rt_thread_t tcp_thread_hdl = RT_NULL;
static int tcp_socket_fd = -1;
static bool is_connected = false;

/* 信号量 */
static struct rt_semaphore net_ready_sem;
static struct rt_semaphore scan_done_sem;
static struct rt_semaphore disconnect_sem;
static struct rt_semaphore tcp_exit_sem;

/* 回调函数指针 */
static on_command_callback  cmd_cb = RT_NULL;   /* 指令回调 → 飞控 */
static send_data_callback   send_cb = RT_NULL;   /* 发送回调 → 上位机 */

/* ===== 内部函数声明 ===== */
static void tcp_thread_entry(void *param);
static void wifi_thread_entry(void *param);
static void print_wlan_info(struct rt_wlan_info *info, int idx);
void wlan_scan_handler(int event, struct rt_wlan_buff *buff, void *param);
void wlan_scan_done(int event, struct rt_wlan_buff *buff, void *param);
void wlan_ready(int event, struct rt_wlan_buff *buff, void *param);
void wlan_disconnect(int event, struct rt_wlan_buff *buff, void *param);

/* ===== WiFi事件处理 ===== */
static void print_wlan_info(struct rt_wlan_info *info, int index)
{
    if (index == 0) {
        rt_kprintf("  %-32.32s %-18s %-12s %4d %3d\n",
                   "SSID", "MAC", "security", "rssi","ch");
    }
    rt_kprintf("  %-32.32s %02x:%02x:%02x:%02x:%02x:%02x",
               &info->ssid.val[0],
               info->bssid[0], info->bssid[1], info->bssid[2],
               info->bssid[3], info->bssid[4], info->bssid[5]);
    /* 安全性和其他信息省略... */
}

void wlan_scan_handler(int event, struct rt_wlan_buff *buff, void *param)
{
    static int cnt = 0;
    print_wlan_info((struct rt_wlan_info *)buff->data, cnt++);
}

void wlan_scan_done(int event, struct rt_wlan_buff *buff, void *param)
{
    rt_sem_release(&scan_done_sem);
}

void wlan_ready(int event, struct rt_wlan_buff *buff, void *param)
{
    rt_sem_release(&net_ready_sem);
}

void wlan_disconnect(int event, struct rt_wlan_buff *buff, void *param)
{
    is_connected = false;
    rt_sem_release(&disconnect_sem);
}

/* ===== TCP接收处理核心 ===== */
static void parse_and_dispatch(char *data, int len)
{
    char cmd_char = data[0];
    float param_val = 0.0f;

    /* 尝试解析可选参数: 格式 "X,数值\n" */
    if (len > 2 && data[1] == ',') {
        /* 有参数, 例如 "2,50\n" 表示上升50 */
        param_val = atof(&data[2]);
    } else {
        /* 无参数,使用my_config.h中定义的默认值 */
        switch (cmd_char) {
            case '2': case '3':  param_val = DEFAULT_THROTTLE_STEP; break;
            case '4': case '5': case '6': case '7':
                                   param_val = DEFAULT_TILT_ANGLE; break;
            case '8': case '9':  param_val = DEFAULT_YAW_RATE; break;
            default:             param_val = 0; break;
        }
    }

    LOG_D("[TCP] Cmd='%c', param=%.1f", cmd_char, param_val);

    /* 通过回调通知飞控模块 */
    if (cmd_cb != RT_NULL) {
        cmd_cb((CmdCode_e)cmd_char, param_val);
    }
}

/* ===== TCP客户端线程 ===== */
static void tcp_thread_entry(void *parameter)
{
    char *rx_buf = rt_malloc(TCP_BUFSZ);
    if (!rx_buf) goto __exit;

    while (1) {
        /* ---- 创建socket并连接 ---- */
        tcp_socket_fd = sal_socket(AF_INET, SOCK_STREAM, 0);
        if (tcp_socket_fd < 0) {
            LOG_E("Socket create failed");
            rt_thread_mdelay(3000);
            continue;
        }

        /* DNS解析服务器地址 */
        struct hostent *host = sal_gethostbyname(SERVER_IP);
        if (!host) {
            LOG_E("DNS resolve failed for %s", SERVER_IP);
            sal_closesocket(tcp_socket_fd);
            rt_thread_mdelay(3000);
            continue;
        }

        struct sockaddr_in srv_addr;
        srv_addr.sin_family = AF_INET;
        srv_addr.sin_port = htons(SERVER_PORT);


        srv_addr.sin_addr.s_addr = ((struct in_addr *)host->h_addr)->s_addr;

        memset(&srv_addr.sin_zero, 0, sizeof(srv_addr.sin_zero));

        /* 连接服务器 */
        if (sal_connect(tcp_socket_fd, (struct sockaddr *)&srv_addr, sizeof(srv_addr)) < 0) {
            LOG_E("Connect to %s:%d failed, retry in 3s...", SERVER_IP, SERVER_PORT);
            sal_closesocket(tcp_socket_fd);
            tcp_socket_fd = -1;
            rt_thread_mdelay(3000);
            continue;
        }

        is_connected = true;
        LOG_I("Connected to %s:%d OK!", SERVER_IP, SERVER_PORT);


        /* TODO: setsockopt 超时设置 - 需要通过 sal_setsockopt 调用，暂略 */
        (void)TCP_RECV_TIMEOUT_S;

        /* ---- 连接建立后发一次hello ---- */
        const char *hello = "MyCopter connected!\n";

        sal_sendto(tcp_socket_fd, hello, strlen(hello), 0, NULL, 0);


        /* ---- 主接收循环 ---- */
        while (1) {

//            // 当前（错误——每次循环都在发心跳包）:
//            int n = sal_sendto(tcp_socket_fd, hello, strlen(hello), 0, NULL, 0);
//
//            // 改为（正确——应该是接收数据）:
            int n = sal_recvfrom(tcp_socket_fd, rx_buf, TCP_BUFSZ-1, 0, NULL, 0);

            if (n > 0) {
                rx_buf[n] = '\0';
                /* 去掉末尾换行符 */
                if (n > 0 && rx_buf[n-1] == '\n') rx_buf[n-1] = '\0';
                if (n > 0 && rx_buf[n-2] == '\r') rx_buf[n-2] = '\0';

                LOG_I("[RX] '%s'", rx_buf);

                /* LED闪烁表示收到数据 */
                rt_pin_write(PIN_LED1, PIN_LOW);
                rt_thread_mdelay(80);
                rt_pin_write(PIN_LED1, PIN_HIGH);

                /* 解析并分发给飞控 */
                parse_and_dispatch(rx_buf, strlen(rx_buf));

            } else if (n == 0) {
                LOG_W("Server closed connection");
                break;
            }
            /* n<0 且为超时时继续等待 */

            rt_thread_mdelay(10);  /* 减少CPU占用 */
        }

        /* 断连清理 */
        is_connected = false;
        sal_closesocket(tcp_socket_fd);
        tcp_socket_fd = -1;
        LOG_W("Disconnected, will reconnect...");
        rt_thread_mdelay(2000);
    }

__exit:
    if (tcp_socket_fd >= 0) sal_closesocket(tcp_socket_fd);
    if (rx_buf) rt_free(rx_buf);
    rt_sem_release(&tcp_exit_sem);
}

/* ===== WiFi管理线程 ===== */
static void wifi_thread_entry(void *parameter)
{
    static int inited = 0;
    if (!inited) {
        rt_sem_init(&scan_done_sem, "scan_done", 0, RT_IPC_FLAG_FIFO);
        rt_sem_init(&net_ready_sem, "net_ready", 0, RT_IPC_FLAG_FIFO);
        rt_sem_init(&disconnect_sem, "discon", 0, RT_IPC_FLAG_FIFO);
        rt_sem_init(&tcp_exit_sem, "tcp_exit", 0, RT_IPC_FLAG_FIFO);
        inited = 1;
    }

    rt_wlan_register_event_handler(RT_WLAN_EVT_SCAN_REPORT, wlan_scan_handler, NULL);
    rt_wlan_register_event_handler(RT_WLAN_EVT_SCAN_DONE, wlan_scan_done, NULL);
    rt_wlan_register_event_handler(RT_WLAN_EVT_READY, wlan_ready, NULL);
    rt_wlan_register_event_handler(RT_WLAN_EVT_STA_DISCONNECTED, wlan_disconnect, NULL);

    while (1) {
        rt_thread_mdelay(500);

        /* 扫描AP */
        if (rt_wlan_scan() != RT_EOK) { LOG_E("WLAN scan failed"); continue; }
        rt_sem_take(&scan_done_sem, RT_WAITING_FOREVER);

        /* 连接指定WiFi */
        LOG_I("Connecting to AP: %s ...", WLAN_SSID);
        if (rt_wlan_connect(WLAN_SSID, WLAN_PASSWORD) != RT_EOK) {
            LOG_E("Connect AP failed!");
            rt_thread_mdelay(5000);
            continue;
        }

        /* 等待获取IP */
        if (rt_sem_take(&net_ready_sem, rt_tick_from_millisecond(15000)) == RT_EOK) {
            LOG_I("Networking ready!");

            /* 启动TCP线程 */
            if (tcp_thread_hdl) {
                rt_sem_take(&tcp_exit_sem, RT_WAITING_FOREVER);
                tcp_thread_hdl = RT_NULL;
            }
            tcp_thread_hdl = rt_thread_create("tcp_cli", tcp_thread_entry,
                                               NULL, 4096, 10, 5);
            if (tcp_thread_hdl) rt_thread_startup(tcp_thread_hdl);

        } else {
            LOG_W("Wait IP timeout!");
        }

        /* 等待断连后重连 */
        rt_sem_take(&disconnect_sem, RT_WAITING_FOREVER);
        LOG_I("Network disconnected, reconnecting...");
    }
}

/* ===== 接口实现 ===== */

int comm_init(void)
{
    return RT_EOK;  /* 实际初始化在comm_start中进行 */
}

int comm_start(on_command_callback on_cmd, send_data_callback on_send)
{
    cmd_cb = on_cmd;
    send_cb = on_send;

    rt_thread_t wifi_thr = rt_thread_create("wifi_mgr", wifi_thread_entry,
                                            NULL, 8192, 10, 5);
    if (wifi_thr) {
        rt_thread_startup(wifi_thr);
        return RT_EOK;
    }
    return RT_ERROR;
}

int comm_send(const char *data, int len)
{
    if (is_connected && tcp_socket_fd >= 0) {

        return sal_sendto(tcp_socket_fd, data, (size_t)len,0,NULL,0);

    }
    return -1;
}

int comm_sendf(const char *fmt, ...)
{
    char buf[TCP_BUFSZ];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    return comm_send(buf, len);
}

bool comm_is_connected(void)
{
    return is_connected;
}
