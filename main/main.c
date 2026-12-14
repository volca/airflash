/*
 * AirFlash — ESP32-S3 无线串口桥 / 无线烧录器
 *
 *   Laptop (Wi-Fi/TCP)  <-->  ESP32-S3-USB-Bridge  <--UART + EN/IO0-->  目标 ESP32
 *
 * 两个 TCP 端口:
 *   3333 (data): 纯二进制透传, TCP <-> UART1, 不做任何解析
 *   3334 (ctrl): 行文本命令, 用来控制目标的 EN / IO0 和桥的 UART 参数
 *
 * 为什么控制通道要独立: 烧录过程中数据流是 esptool 的二进制协议, 在数据通道里
 * 做“关键字匹配”既可能误判, 也无法保证命令的字节边界, 所以控制走独立端口。
 *
 * 硬件 (ESP32-S3-USB-Bridge 官方 12-pin 扩展口):
 *   IO8  -> 目标 EN   (板上 Reset 按键也接在这条线上, 按下拉低)
 *   IO9  -> 目标 IO0  (板上 Boot  按键也接在这条线上, 按下拉低)
 *   IO40 -> 目标 TX   (桥的 RX)
 *   IO41 <- 目标 RX   (桥的 TX)
 *   GND  -> 目标 GND  (必须共地)
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_rom_sys.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#if CONFIG_AIRFLASH_MDNS
#include "mdns.h"
#endif

#include "lwip/inet.h"
#include "lwip/sockets.h"

#define TAG "airflash"

/* ------------------------------------------------------------------ */
/* 配置                                                                */
/* ------------------------------------------------------------------ */

#define BRIDGE_UART         UART_NUM_1
#define PIN_UART_TX         CONFIG_AIRFLASH_UART_TX_GPIO
#define PIN_UART_RX         CONFIG_AIRFLASH_UART_RX_GPIO
#define PIN_TARGET_EN       CONFIG_AIRFLASH_TARGET_EN_GPIO
#define PIN_TARGET_BOOT     CONFIG_AIRFLASH_TARGET_BOOT_GPIO

#define DATA_PORT           ((uint16_t)CONFIG_AIRFLASH_TCP_PORT)
#define CTRL_PORT           ((uint16_t)CONFIG_AIRFLASH_CTRL_PORT)

#define UART_BAUD_DEFAULT   CONFIG_AIRFLASH_UART_BAUD
#define UART_RX_BUF_SIZE    CONFIG_AIRFLASH_UART_RX_BUFFER
#define UART_TX_BUF_SIZE    CONFIG_AIRFLASH_UART_TX_BUFFER

/* esptool 的 CHANGE_BAUDRATE 命令 opcode */
#define ESP_OP_CHANGE_BAUD  0x0F

/* ------------------------------------------------------------------ */
/* 全局状态                                                            */
/* ------------------------------------------------------------------ */

static SemaphoreHandle_t s_client_lock;     /* 保护 s_client_fd */
static int               s_client_fd = -1;  /* 当前数据连接, -1 表示没有 */
static volatile bool     s_flash_mode = false;
static int               s_uart_baud = UART_BAUD_DEFAULT;

static EventGroupHandle_t s_wifi_events;
#define WIFI_CONNECTED_BIT BIT0
static char s_ip[16] = "0.0.0.0";

/* ------------------------------------------------------------------ */
/* UART <-> TCP 透传                                                   */
/* ------------------------------------------------------------------ */

/* 把 len 字节完整写到当前数据连接。返回 false 表示没有客户端或发送失败。 */
static bool client_write_all(const uint8_t *buf, size_t len)
{
    bool ok = false;

    xSemaphoreTake(s_client_lock, portMAX_DELAY);
    int fd = s_client_fd;
    if (fd >= 0) {
        ok = true;
        size_t off = 0;
        while (off < len) {
            int n = send(fd, buf + off, len - off, 0);
            if (n > 0) {
                off += (size_t)n;
                continue;
            }
            if (n < 0 && errno == EINTR) {
                continue;
            }
            /* 客户端长时间不读 (SO_SNDTIMEO) 或连接已断: 摘掉它。
             * 这里只 shutdown, 由持有该 fd 的任务负责 close, 避免 fd 复用竞争。 */
            ESP_LOGW(TAG, "tcp send failed (errno=%d), dropping data client", errno);
            shutdown(fd, SHUT_RDWR);
            s_client_fd = -1;
            ok = false;
            break;
        }
    }
    xSemaphoreGive(s_client_lock);

    return ok;
}

/* 目标串口 -> 电脑 */
static void uart_to_tcp_task(void *arg)
{
    uint8_t buf[1024];

    for (;;) {
        /* 有数据就立刻返回, 没有则最多等 20 ms */
        int n = uart_read_bytes(BRIDGE_UART, buf, sizeof(buf), pdMS_TO_TICKS(20));
        if (n > 0) {
            client_write_all(buf, (size_t)n);
        }
    }
}

/* ------------------------------------------------------------------ */
/* esptool CHANGE_BAUDRATE 嗅探                                        */
/*                                                                    */
/* esptool 用 --baud > 115200 时, 会先发一条 SLIP 命令帧 0x0F, 收到     */
/* 目标的 ACK 后双方一起切波特率。桥如果不同步切换, 链路立刻失步。      */
/* 这里只观察 host->target 方向的字节流 (不改动数据), 解析出完整帧后     */
/* 在 TX 排空 + 30 ms 后再切 UART 波特率。                             */
/* ------------------------------------------------------------------ */

/* esptool 的命令帧: 0xC0 | dir(1) | op(1) | len(2) | checksum(4) | data(len) | 0xC0
 * 注意 len 只算 data, 校验和的 4 个字节不算在内 —— 这是之前解析出错的地方。 */
typedef struct {
    uint8_t  state;
    uint8_t  op;
    uint16_t len;       /* header 里的 data 长度 */
    uint16_t total;     /* len + 4 (checksum) */
    uint16_t idx;
    uint8_t  payload[4];/* data 的前 4 字节, 即新波特率 */
} slip_probe_t;

static void slip_probe_reset(slip_probe_t *p)
{
    memset(p, 0, sizeof(*p));
}

/* 喂一个字节; 完整解析出一条 CHANGE_BAUDRATE 命令帧时返回 true */
static bool slip_probe_feed(slip_probe_t *p, uint8_t b)
{
    switch (p->state) {
    case 0:                                 /* 等帧头 */
        if (b == 0xC0) {
            p->state = 1;
        }
        break;

    case 1:                                 /* 方向: 0x00 = 命令 */
        if (b == 0xC0) {
            break;                          /* 连续帧头 */
        }
        if (b != 0x00) {
            p->state = 0;
            break;
        }
        p->state = 2;
        break;

    case 2:
        p->op = b;
        p->state = 3;
        break;

    case 3:
        p->len = b;
        p->state = 4;
        break;

    case 4:
        p->len |= (uint16_t)b << 8;
        p->idx = 0;
        p->total = (uint16_t)(p->len + 4);  /* 跳过 4 字节校验和 */
        if (p->total > 68) {
            p->state = 0;
        } else {
            p->state = 5;
        }
        break;

    case 5:                                 /* 帧体: 4 字节校验和 + data */
        if (b == 0xDB) {
            p->state = 6;
        } else if (b == 0xC0) {
            p->state = 0;                   /* 帧被截断, 重新找帧头 */
        } else {
            if (p->idx >= 4 && p->idx < 8) {
                p->payload[p->idx - 4] = b;
            }
            p->idx++;
            if (p->idx >= p->total) {
                p->state = 7;
            }
        }
        break;

    case 6:                                 /* 转义字节 */
        if (p->idx >= 4 && p->idx < 8) {
            p->payload[p->idx - 4] = (b == 0xDC) ? 0xC0 : 0xDB;
        }
        p->idx++;
        p->state = (p->idx >= p->total) ? 7 : 5;
        break;

    case 7:                                 /* 等帧尾 */
        p->state = 0;
        if (b == 0xC0 && p->op == ESP_OP_CHANGE_BAUD && p->len >= 4) {
            return true;
        }
        break;

    default:
        p->state = 0;
        break;
    }

    return false;
}

static void uart_apply_baud(uint32_t baud)
{
    /* 等 TX 真正发完再切, 否则帧尾会被新波特率打乱 */
    uart_wait_tx_done(BRIDGE_UART, pdMS_TO_TICKS(500));
    /* 目标此刻还要用旧波特率回 ACK, 给它留出时间, 让上行数据先转发出去 */
    vTaskDelay(pdMS_TO_TICKS(30));

    if (uart_set_baudrate(BRIDGE_UART, baud) == ESP_OK) {
        s_uart_baud = (int)baud;
        ESP_LOGI(TAG, "uart baud -> %u", (unsigned)baud);
    } else {
        ESP_LOGE(TAG, "uart baud switch to %u failed", (unsigned)baud);
    }
}

/* 电脑 -> 目标串口 */
static void data_client_task(void *arg)
{
    int fd = (int)(intptr_t)arg;
    uint8_t buf[1024];
    slip_probe_t probe;

    slip_probe_reset(&probe);

    for (;;) {
        int n = recv(fd, buf, sizeof(buf), 0);
        if (n > 0) {
            bool baud_changed = false;
            uint32_t new_baud = 0;

            if (s_flash_mode && CONFIG_AIRFLASH_BAUD_FOLLOW) {
                for (int i = 0; i < n; i++) {
                    if (slip_probe_feed(&probe, buf[i])) {
                        new_baud = (uint32_t)probe.payload[0]
                                 | ((uint32_t)probe.payload[1] << 8)
                                 | ((uint32_t)probe.payload[2] << 16)
                                 | ((uint32_t)probe.payload[3] << 24);
                        if (new_baud >= 9600 && new_baud <= 6000000) {
                            baud_changed = true;
                        }
                    }
                }
            }

            /* 写进 UART TX ring buffer; 缓冲区满时会阻塞, 自然对 TCP 施加背压 */
            uart_write_bytes(BRIDGE_UART, buf, (size_t)n);

            if (baud_changed) {
                uart_apply_baud(new_baud);
                slip_probe_reset(&probe);
            }
        } else if (n == 0) {
            ESP_LOGI(TAG, "data client closed");
            break;
        } else if (errno == EINTR) {
            continue;
        } else {
            ESP_LOGW(TAG, "tcp recv error (errno=%d)", errno);
            break;
        }
    }

    xSemaphoreTake(s_client_lock, portMAX_DELAY);
    if (s_client_fd == fd) {
        s_client_fd = -1;
    }
    xSemaphoreGive(s_client_lock);
    close(fd);

    vTaskDelete(NULL);
}

/* ------------------------------------------------------------------ */
/* Socket 辅助                                                         */
/* ------------------------------------------------------------------ */

static void tune_socket(int fd, int snd_timeout_ms)
{
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));

    struct timeval tv = {
        .tv_sec = snd_timeout_ms / 1000,
        .tv_usec = (snd_timeout_ms % 1000) * 1000,
    };
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
}

static int create_listen_socket(uint16_t port)
{
    int fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (fd < 0) {
        ESP_LOGE(TAG, "socket() failed, errno=%d", errno);
        abort();
    }

    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(port),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };

    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        ESP_LOGE(TAG, "bind(%u) failed, errno=%d", (unsigned)port, errno);
        close(fd);
        abort();
    }
    if (listen(fd, 2) != 0) {
        ESP_LOGE(TAG, "listen(%u) failed, errno=%d", (unsigned)port, errno);
        close(fd);
        abort();
    }

    return fd;
}

static void data_server_task(void *arg)
{
    int listen_fd = create_listen_socket(DATA_PORT);
    ESP_LOGI(TAG, "data port %u listening", (unsigned)DATA_PORT);

    for (;;) {
        struct sockaddr_in peer;
        socklen_t peer_len = sizeof(peer);

        int fd = accept(listen_fd, (struct sockaddr *)&peer, &peer_len);
        if (fd < 0) {
            if (errno != EINTR) {
                ESP_LOGW(TAG, "accept failed, errno=%d", errno);
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            continue;
        }

        tune_socket(fd, 1000);

        /* 同一时刻只服务一个数据连接: 新连接把旧的踢掉 (只 shutdown,
         * 旧连接由它自己的任务 close) */
        xSemaphoreTake(s_client_lock, portMAX_DELAY);
        if (s_client_fd >= 0) {
            ESP_LOGW(TAG, "new data client replaces the previous one");
            shutdown(s_client_fd, SHUT_RDWR);
        }
        s_client_fd = fd;
        xSemaphoreGive(s_client_lock);

        ESP_LOGI(TAG, "data client from %s", inet_ntoa(peer.sin_addr));

        if (xTaskCreate(data_client_task, "data_cli", 4096,
                        (void *)(intptr_t)fd, 8, NULL) != pdPASS) {
            ESP_LOGE(TAG, "failed to create data client task");
            xSemaphoreTake(s_client_lock, portMAX_DELAY);
            if (s_client_fd == fd) {
                s_client_fd = -1;
            }
            xSemaphoreGive(s_client_lock);
            close(fd);
        }
    }
}

/* ------------------------------------------------------------------ */
/* 目标芯片复位 / 进入下载模式                                          */
/*                                                                    */
/* EN / IO0 配成开漏: "1" = 释放 (靠目标板上的上拉),  "0" = 拉低。      */
/* 板上 Reset / Boot 按键是直接对地的, 开漏可以避免和按键对推。         */
/* ------------------------------------------------------------------ */

static void target_ctrl_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_TARGET_EN) | (1ULL << PIN_TARGET_BOOT),
        .mode = GPIO_MODE_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    /* 释放两条线, 让目标正常运行 */
    gpio_set_level(PIN_TARGET_BOOT, 1);
    gpio_set_level(PIN_TARGET_EN, 1);
}

/* 把桥的 UART 恢复到默认波特率 (上一次烧录可能把它留在 921600) */
static void uart_baud_restore(void)
{
    if (s_uart_baud != UART_BAUD_DEFAULT) {
        uart_wait_tx_done(BRIDGE_UART, pdMS_TO_TICKS(200));
        uart_set_baudrate(BRIDGE_UART, UART_BAUD_DEFAULT);
        uart_flush_input(BRIDGE_UART);
        s_uart_baud = UART_BAUD_DEFAULT;
        ESP_LOGI(TAG, "uart baud restored to %d", UART_BAUD_DEFAULT);
    }
}

/* 时序等价于 esptool 通过 DTR/RTS 做的 classic reset:
 *   IO0 高 + EN 低  ->  IO0 低  ->  EN 高 (芯片采样到 IO0=0, 进下载模式)  ->  IO0 高 */
static void target_enter_bootloader(void)
{
    ESP_LOGI(TAG, "target: enter download mode");

    gpio_set_level(PIN_TARGET_BOOT, 1);
    gpio_set_level(PIN_TARGET_EN, 0);           /* 按住复位 */
    vTaskDelay(pdMS_TO_TICKS(100));

    gpio_set_level(PIN_TARGET_BOOT, 0);         /* 拉低 IO0 */
    esp_rom_delay_us(2000);

    gpio_set_level(PIN_TARGET_EN, 1);           /* 释放复位, 锁存 boot 模式 */
    vTaskDelay(pdMS_TO_TICKS(50));

    gpio_set_level(PIN_TARGET_BOOT, 1);         /* 释放 IO0 */
    vTaskDelay(pdMS_TO_TICKS(100));             /* 等 ROM 稳定 */

    /* 丢掉 ROM 启动时的输出, 让 esptool 从干净状态开始 sync */
    uart_flush_input(BRIDGE_UART);
    s_flash_mode = true;
}

static void target_reset(void)
{
    ESP_LOGI(TAG, "target: reset to application");

    uart_baud_restore();

    gpio_set_level(PIN_TARGET_BOOT, 1);
    gpio_set_level(PIN_TARGET_EN, 0);
    vTaskDelay(pdMS_TO_TICKS(100));
    gpio_set_level(PIN_TARGET_EN, 1);

    s_flash_mode = false;
    vTaskDelay(pdMS_TO_TICKS(50));
}

/* ------------------------------------------------------------------ */
/* 控制通道                                                            */
/* ------------------------------------------------------------------ */

static void send_str(int fd, const char *s)
{
    size_t left = strlen(s);
    while (left > 0) {
        int n = send(fd, s, left, 0);
        if (n > 0) {
            s += n;
            left -= (size_t)n;
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else {
            return;
        }
    }
}

static void handle_ctrl_line(int fd, char *line)
{
    char reply[128];

    if (strcasecmp(line, "PING") == 0) {
        send_str(fd, "OK PONG\n");

    } else if (strcasecmp(line, "FLASH") == 0 ||
               strcasecmp(line, "ENTER_BOOT") == 0 ||
               strcasecmp(line, "FLASH_MODE_ON") == 0) {
        uart_baud_restore();
        target_enter_bootloader();
        send_str(fd, "OK BOOT\n");

    } else if (strcasecmp(line, "RESET") == 0 ||
               strcasecmp(line, "FLASH_MODE_OFF") == 0) {
        target_reset();
        send_str(fd, "OK RESET\n");

    } else if (strncasecmp(line, "BAUD ", 5) == 0) {
        int baud = atoi(line + 5);
        if (baud < 1200 || baud > 6000000) {
            send_str(fd, "ERR BAUD_RANGE\n");
        } else {
            uart_wait_tx_done(BRIDGE_UART, pdMS_TO_TICKS(200));
            uart_set_baudrate(BRIDGE_UART, baud);
            s_uart_baud = baud;
            snprintf(reply, sizeof(reply), "OK BAUD %d\n", baud);
            send_str(fd, reply);
        }

    } else if (strcasecmp(line, "INFO") == 0) {
        snprintf(reply, sizeof(reply), "OK INFO ip=%s baud=%d flash=%d client=%d\n",
                 s_ip, s_uart_baud, s_flash_mode ? 1 : 0,
                 s_client_fd >= 0 ? 1 : 0);
        send_str(fd, reply);

    } else {
        send_str(fd, "ERR UNKNOWN\n");
    }
}

static void ctrl_server_task(void *arg)
{
    int listen_fd = create_listen_socket(CTRL_PORT);
    char line[128];
    size_t len = 0;

    ESP_LOGI(TAG, "ctrl port %u listening", (unsigned)CTRL_PORT);

    for (;;) {
        struct sockaddr_in peer;
        socklen_t peer_len = sizeof(peer);

        int fd = accept(listen_fd, (struct sockaddr *)&peer, &peer_len);
        if (fd < 0) {
            if (errno != EINTR) {
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            continue;
        }

        /* 控制连接一次只服务一个, 且带超时, 防止 idle 连接卡住别的客户端 */
        struct timeval rcv = { .tv_sec = 30, .tv_usec = 0 };
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &rcv, sizeof(rcv));
        tune_socket(fd, 2000);

        len = 0;
        for (;;) {
            char c;
            int n = recv(fd, &c, 1, 0);
            if (n <= 0) {
                break;
            }
            if (c == '\r' || c == '\n') {
                if (len == 0) {
                    continue;
                }
                line[len] = '\0';
                handle_ctrl_line(fd, line);
                len = 0;
            } else if (len < sizeof(line) - 1) {
                line[len++] = c;
            } else {
                len = 0;
                send_str(fd, "ERR LINE_TOO_LONG\n");
            }
        }

        close(fd);
    }
}

/* ------------------------------------------------------------------ */
/* Wi-Fi                                                               */
/* ------------------------------------------------------------------ */

#if CONFIG_AIRFLASH_MDNS
/* 拿到 IP 之后广播 <hostname>.local; 只在第一次成功时初始化 */
static void mdns_start_once(void)
{
    static bool started = false;

    if (started) {
        return;
    }

    esp_err_t err = mdns_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "mdns_init failed: %s", esp_err_to_name(err));
        return;
    }

    err = mdns_hostname_set(CONFIG_AIRFLASH_MDNS_HOSTNAME);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "mdns_hostname_set failed: %s", esp_err_to_name(err));
    }
    mdns_instance_name_set("AirFlash Bridge");
    mdns_service_add(NULL, "_airflash", "_tcp", DATA_PORT, NULL, 0);

    started = true;
    ESP_LOGI(TAG, "mdns: %s.local -> %s", CONFIG_AIRFLASH_MDNS_HOSTNAME, s_ip);
}
#endif

static void wifi_event_handler(void *arg, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    if (base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();

    } else if (base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *e = (wifi_event_sta_disconnected_t *)event_data;
        ESP_LOGW(TAG, "wifi disconnected (reason=%d), reconnecting", e->reason);
        xEventGroupClearBits(s_wifi_events, WIFI_CONNECTED_BIT);
        esp_wifi_connect();

    } else if (base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)event_data;
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&e->ip_info.ip));
        ESP_LOGI(TAG, "got ip %s", s_ip);
        xEventGroupSetBits(s_wifi_events, WIFI_CONNECTED_BIT);
    }
}

static void wifi_start(void)
{
    s_wifi_events = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_t *netif = esp_netif_create_default_wifi_sta();
    esp_netif_set_hostname(netif, "airflash");

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               wifi_event_handler, NULL));

    wifi_config_t wc = { 0 };
    snprintf((char *)wc.sta.ssid, sizeof(wc.sta.ssid), "%s", CONFIG_AIRFLASH_WIFI_SSID);
    snprintf((char *)wc.sta.password, sizeof(wc.sta.password), "%s",
             CONFIG_AIRFLASH_WIFI_PASSWORD);
    wc.sta.threshold.authmode = (wc.sta.password[0] == '\0')
                                ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* 关掉省电, 否则 TCP 往返时延会到几十甚至上百毫秒, esptool 会频繁超时 */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
}

/* ------------------------------------------------------------------ */
/* 入口                                                                */
/* ------------------------------------------------------------------ */

static void uart_bridge_init(void)
{
    const uart_config_t cfg = {
        .baud_rate = UART_BAUD_DEFAULT,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(BRIDGE_UART, UART_RX_BUF_SIZE,
                                        UART_TX_BUF_SIZE, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(BRIDGE_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(BRIDGE_UART, PIN_UART_TX, PIN_UART_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_LOGI(TAG, "uart%d tx=%d rx=%d baud=%d, ring rx=%d tx=%d",
             BRIDGE_UART, PIN_UART_TX, PIN_UART_RX, UART_BAUD_DEFAULT,
             UART_RX_BUF_SIZE, UART_TX_BUF_SIZE);
}

void app_main(void)
{
    ESP_LOGI(TAG, "AirFlash bridge starting");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    s_client_lock = xSemaphoreCreateMutex();
    configASSERT(s_client_lock != NULL);

    target_ctrl_init();
    uart_bridge_init();
    wifi_start();

    xTaskCreate(uart_to_tcp_task, "uart_tcp", 4096, NULL, 10, NULL);
    xTaskCreate(data_server_task, "data_srv", 4096, NULL, 6, NULL);
    xTaskCreate(ctrl_server_task, "ctrl_srv", 4096, NULL, 5, NULL);

    xEventGroupWaitBits(s_wifi_events, WIFI_CONNECTED_BIT,
                        pdFALSE, pdTRUE, portMAX_DELAY);

    /* mDNS 放在 app_main 里初始化, 避免占用系统事件任务的栈 */
#if CONFIG_AIRFLASH_MDNS
    mdns_start_once();
#endif

    ESP_LOGI(TAG, "ready: data=%s:%u ctrl=%s:%u",
             s_ip, (unsigned)DATA_PORT, s_ip, (unsigned)CTRL_PORT);
}