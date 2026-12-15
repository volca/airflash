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
#include "esp_timer.h"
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
#define RFC2217_PORT        ((uint16_t)CONFIG_AIRFLASH_RFC2217_PORT)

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
static bool              s_client_rfc2217 = false; /* 当前会话是 RFC2217 (数据里的 0xFF 要双写) */
static volatile bool     s_flash_mode = false;
static int               s_uart_baud = UART_BAUD_DEFAULT;
static bool              s_rfc_dtr = true;  /* RFC2217 客户端报告的 DTR 逻辑状态 */
static bool              s_rfc_rts = true;
static esp_timer_handle_t s_rfc_idle_timer; /* 延后应用 (DTR=1,RTS=1) 的过渡态 */

static EventGroupHandle_t s_wifi_events;
#define WIFI_CONNECTED_BIT BIT0
static char s_ip[16] = "0.0.0.0";

/* ------------------------------------------------------------------ */
/* UART <-> TCP 透传                                                   */
/* ------------------------------------------------------------------ */

static bool sock_send_all(int fd, const uint8_t *buf, size_t len)
{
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
        return false;
    }
    return true;
}

/* RFC2217 数据流里 0xFF 是 Telnet IAC, 必须双写 */
static bool sock_send_escaped(int fd, const uint8_t *buf, size_t len)
{
    uint8_t tmp[256];
    size_t o = 0;

    for (size_t i = 0; i < len; i++) {
        if (o + 2 > sizeof(tmp)) {
            if (!sock_send_all(fd, tmp, o)) {
                return false;
            }
            o = 0;
        }
        tmp[o++] = buf[i];
        if (buf[i] == 0xFF) {
            tmp[o++] = 0xFF;
        }
    }
    return (o == 0) ? true : sock_send_all(fd, tmp, o);
}

/* 把 len 字节完整写到当前数据连接。返回 false 表示没有客户端或发送失败。 */
static bool client_write_all(const uint8_t *buf, size_t len)
{
    bool ok = false;

    xSemaphoreTake(s_client_lock, portMAX_DELAY);
    int fd = s_client_fd;
    if (fd >= 0) {
        ok = s_client_rfc2217 ? sock_send_escaped(fd, buf, len)
                              : sock_send_all(fd, buf, len);
        if (!ok) {
            /* 客户端长时间不读 (SO_SNDTIMEO) 或连接已断: 摘掉它。
             * 这里只 shutdown, 由持有该 fd 的任务负责 close, 避免 fd 复用竞争。 */
            ESP_LOGW(TAG, "tcp send failed (errno=%d), dropping client", errno);
            shutdown(fd, SHUT_RDWR);
            s_client_fd = -1;
            s_client_rfc2217 = false;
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
        s_client_rfc2217 = false;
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
        s_client_rfc2217 = false;
        xSemaphoreGive(s_client_lock);

        ESP_LOGI(TAG, "data client from %s", inet_ntoa(peer.sin_addr));

        if (xTaskCreate(data_client_task, "data_cli", 4096,
                        (void *)(intptr_t)fd, 8, NULL) != pdPASS) {
            ESP_LOGE(TAG, "failed to create data client task");
            xSemaphoreTake(s_client_lock, portMAX_DELAY);
            if (s_client_fd == fd) {
                s_client_fd = -1;
                s_client_rfc2217 = false;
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
/* RFC2217 服务端 (端口 3335)                                          */
/*                                                                    */
/* 让 esptool / pyserial 直接用 -p rfc2217://IP:3335, 并且默认的        */
/* --before default-reset / --after hard-reset 开箱可用:               */
/*   DTR/RTS (Telnet SET_CONTROL) -> EN/IO0                           */
/*   SET_BAUDRATE -> 直接切 UART 波特率                                */
/* ------------------------------------------------------------------ */

#define RFC2217_OPT_COM_PORT    0x2C

/* 与官方 usb_wireless_bridge 示例相同的 DTR/RTS -> EN/BOOT 映射:
 *   dtr=0, rts=1 -> EN 拉低(复位), IO0 高
 *   dtr=1, rts=0 -> EN 释放, IO0 拉低(下载模式)
 *   其它组合      -> 两条线都释放
 * (esptool 里 PIN_HIGH=False / PIN_LOW=True, 所以 DTR/RTS 的布尔值即“是否拉低”) */
static void target_apply_lines(bool dtr, bool rts)
{
    bool en = true;
    bool boot = true;

    if (!dtr && rts) {
        en = false;
    } else if (dtr && !rts) {
        boot = false;
    }
    gpio_set_level(PIN_TARGET_EN, en ? 1 : 0);
    gpio_set_level(PIN_TARGET_BOOT, boot ? 1 : 0);
}

/* (DTR=1, RTS=1) 是 esptool classic reset 依次写 DTR/RTS 时的中间态:
 * 它会瞬间释放复位而 IO0 还没来得及拉低, 直接生效就会错过下载模式。
 * 这里延迟再应用, 期间若收到新的 SET_CONTROL 就取消 (同官方示例的做法)。 */
static void rfc2217_idle_timer_cb(void *arg)
{
    gpio_set_level(PIN_TARGET_EN, 1);
    gpio_set_level(PIN_TARGET_BOOT, 1);
}

static void rfc2217_apply_lines(void)
{
    if (s_rfc_dtr && s_rfc_rts) {
        /* pyserial 的 RFC2217 客户端每发一条 SET_CONTROL 都要等应答, 轮询间隔
         * 50 ms, 所以 DTR_ON 和 RTS_OFF 之间可能有 50 ms + WiFi RTT 的间隔;
         * 160 ms 足够覆盖, 同时仍远小于工具里常见的 100~500 ms 复位保持时间。 */
        esp_timer_stop(s_rfc_idle_timer);
        esp_timer_start_once(s_rfc_idle_timer, 160 * 1000);
        return;
    }
    esp_timer_stop(s_rfc_idle_timer);
    target_apply_lines(s_rfc_dtr, s_rfc_rts);
}

static void rfc2217_send_subneg(int fd, uint8_t code, const uint8_t *payload, size_t len)
{
    uint8_t frame[16];
    size_t n = 0;

    frame[n++] = 0xFF;
    frame[n++] = 0xFA;                  /* SB */
    frame[n++] = RFC2217_OPT_COM_PORT;
    frame[n++] = code;
    for (size_t i = 0; i < len && n + 2 < sizeof(frame); i++) {
        if (payload[i] == 0xFF) {
            frame[n++] = 0xFF;
        }
        frame[n++] = payload[i];
    }
    frame[n++] = 0xFF;
    frame[n++] = 0xF0;                  /* SE */

    xSemaphoreTake(s_client_lock, portMAX_DELAY);
    sock_send_all(fd, frame, n);
    xSemaphoreGive(s_client_lock);
}

static void rfc2217_handle_subneg(int fd, const uint8_t *sb, size_t len)
{
    if (len < 2 || sb[0] != RFC2217_OPT_COM_PORT) {
        return;
    }

    uint8_t sub = sb[1];
    const uint8_t *d = sb + 2;
    size_t dlen = len - 2;
    uint8_t resp[8];
    size_t rlen = 0;
    uint8_t code = 0;

    switch (sub) {
    case 0x01:                          /* SET_BAUDRATE: 4 字节大端 */
        if (dlen >= 4) {
            uint32_t baud = ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) |
                            ((uint32_t)d[2] << 8) | (uint32_t)d[3];
            if (baud == 0) {
                baud = (uint32_t)s_uart_baud;
            } else if (baud >= 1200 && baud <= 6000000) {
                /* 先把旧波特率下排队的数据发完再切 */
                uart_wait_tx_done(BRIDGE_UART, pdMS_TO_TICKS(500));
                if (uart_set_baudrate(BRIDGE_UART, baud) == ESP_OK) {
                    s_uart_baud = (int)baud;
                    ESP_LOGI(TAG, "rfc2217 baud -> %u", (unsigned)baud);
                }
            } else {
                baud = (uint32_t)s_uart_baud;
            }
            uint32_t cur = (uint32_t)s_uart_baud;
            resp[0] = (uint8_t)(cur >> 24);
            resp[1] = (uint8_t)(cur >> 16);
            resp[2] = (uint8_t)(cur >> 8);
            resp[3] = (uint8_t)cur;
            code = 0x65;                /* SERVER_SET_BAUDRATE */
            rlen = 4;
        }
        break;

    case 0x02:                          /* SET_DATASIZE: 只支持 8 */
        if (dlen >= 1) {
            resp[0] = (d[0] == 0 || d[0] == 8) ? 8 : 3;
            code = 0x66;
            rlen = 1;
        }
        break;

    case 0x03:                          /* SET_PARITY: 1 = none */
        if (dlen >= 1) {
            resp[0] = (d[0] == 0 || d[0] == 1) ? 1 : 3;
            code = 0x67;
            rlen = 1;
        }
        break;

    case 0x04:                          /* SET_STOPSIZE: 1 = 1 bit */
        if (dlen >= 1) {
            resp[0] = (d[0] == 0 || d[0] == 1) ? 1 : 3;
            code = 0x68;
            rlen = 1;
        }
        break;

    case 0x05:                          /* SET_CONTROL */
        if (dlen >= 1) {
            uint8_t v = d[0];
            bool lines_changed = true;

            resp[0] = v;
            switch (v) {
            case 0x08: s_rfc_dtr = true;  break;    /* DTR ON */
            case 0x09: s_rfc_dtr = false; break;    /* DTR OFF */
            case 0x0B: s_rfc_rts = true;  break;    /* RTS ON */
            case 0x0C: s_rfc_rts = false; break;    /* RTS OFF */
            case 0x07:                              /* REQ DTR */
                resp[0] = s_rfc_dtr ? 0x08 : 0x09;
                lines_changed = false;
                break;
            case 0x0A:                              /* REQ RTS */
                resp[0] = s_rfc_rts ? 0x0B : 0x0C;
                lines_changed = false;
                break;
            default:                                /* 流控 / break: 接受但不做事 */
                lines_changed = false;
                break;
            }
            if (lines_changed) {
                rfc2217_apply_lines();
            }
            code = 0x69;                /* SERVER_SET_CONTROL */
            rlen = 1;
        }
        break;

    case 0x06:                          /* NOTIFY_LINESTATE */
        resp[0] = 0;
        code = 0x6A;
        rlen = 1;
        break;

    case 0x07:                          /* NOTIFY_MODEMSTATE: DSR | CTS */
        resp[0] = 0x30;
        code = 0x6B;
        rlen = 1;
        break;

    case 0x08:                          /* FLOWCONTROL_SUSPEND */
    case 0x09:                          /* FLOWCONTROL_RESUME */
        break;

    case 0x0A:                          /* SET_LINESTATE_MASK */
    case 0x0B:                          /* SET_MODEMSTATE_MASK */
        if (dlen >= 1) {
            resp[0] = d[0];
            code = (sub == 0x0A) ? 0x6E : 0x6F;
            rlen = 1;
        }
        break;

    case 0x0C:                          /* PURGE_DATA */
        if (dlen >= 1) {
            uint8_t v = d[0];
            if (v == 1 || v == 3) {
                uart_flush_input(BRIDGE_UART);
            }
            if (v == 2 || v == 3) {
                uart_wait_tx_done(BRIDGE_UART, pdMS_TO_TICKS(100));
            }
            resp[0] = v;
            code = 0x70;
            rlen = 1;
        }
        break;

    default:
        break;
    }

    if (code != 0) {
        rfc2217_send_subneg(fd, code, resp, rlen);
    }
}

static void rfc_flush_data(uint8_t *buf, size_t *len)
{
    if (*len > 0) {
        uart_write_bytes(BRIDGE_UART, buf, *len);
        *len = 0;
    }
}

/* RFC2217 会话: Telnet 状态机 + 数据透传
 *   数据字节 -> UART
 *   IAC 序列 -> 协商 / 子协商 (不写进 UART)
 *   UART -> 客户端 的路径由 uart_to_tcp_task 统一处理 (按 s_client_rfc2217 转义) */
static void rfc2217_client_task(void *arg)
{
    int fd = (int)(intptr_t)arg;
    uint8_t in[512];
    uint8_t data_buf[1024];
    size_t data_len = 0;
    uint8_t sb[64];
    size_t sb_len = 0;
    uint8_t cmd = 0;
    enum { TS_DATA, TS_IAC, TS_OPT, TS_SB, TS_SB_IAC } st = TS_DATA;

    /* 新会话默认两条控制线都释放 */
    s_rfc_dtr = true;
    s_rfc_rts = true;

    for (;;) {
        int n = recv(fd, in, sizeof(in), 0);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) {
                continue;
            }
            if (n == 0) {
                ESP_LOGI(TAG, "rfc2217 client closed");
            } else {
                ESP_LOGW(TAG, "rfc2217 recv error (errno=%d)", errno);
            }
            break;
        }

        for (int i = 0; i < n; i++) {
            uint8_t b = in[i];

            if (st == TS_DATA) {
                if (b == 0xFF) {
                    rfc_flush_data(data_buf, &data_len);
                    st = TS_IAC;
                } else {
                    data_buf[data_len++] = b;
                    if (data_len == sizeof(data_buf)) {
                        rfc_flush_data(data_buf, &data_len);
                    }
                }
                continue;
            }

            if (st == TS_IAC) {
                if (b == 0xFF) {                        /* 转义的数据 0xFF */
                    data_buf[data_len++] = 0xFF;
                    if (data_len == sizeof(data_buf)) {
                        rfc_flush_data(data_buf, &data_len);
                    }
                    st = TS_DATA;
                } else if (b == 0xFA) {                 /* SB */
                    sb_len = 0;
                    st = TS_SB;
                } else if (b >= 0xFB && b <= 0xFE) {    /* WILL/WONT/DO/DONT */
                    cmd = b;
                    st = TS_OPT;
                } else {                                /* SE / NOP 等 */
                    st = TS_DATA;
                }
                continue;
            }

            if (st == TS_OPT) {
                uint8_t reply[3] = { 0xFF, 0, b };
                if (cmd == 0xFD) {                      /* DO: 客户端要我们启用 */
                    reply[1] = (b == RFC2217_OPT_COM_PORT || b == 0x00) ? 0xFB : 0xFC;
                } else if (cmd == 0xFB) {               /* WILL: 客户端自己启用 */
                    reply[1] = (b == RFC2217_OPT_COM_PORT || b == 0x00) ? 0xFD : 0xFE;
                }
                if (reply[1] != 0) {
                    xSemaphoreTake(s_client_lock, portMAX_DELAY);
                    sock_send_all(fd, reply, 3);
                    xSemaphoreGive(s_client_lock);
                }
                st = TS_DATA;
                continue;
            }

            if (st == TS_SB) {
                if (b == 0xFF) {
                    st = TS_SB_IAC;
                } else if (sb_len < sizeof(sb)) {
                    sb[sb_len++] = b;
                }
                continue;
            }

            /* TS_SB_IAC */
            if (b == 0xF0) {                            /* IAC SE: 子协商结束 */
                rfc_flush_data(data_buf, &data_len);
                rfc2217_handle_subneg(fd, sb, sb_len);
                sb_len = 0;
                st = TS_DATA;
            } else if (b == 0xFF) {
                if (sb_len < sizeof(sb)) {
                    sb[sb_len++] = 0xFF;
                }
                st = TS_SB;
            } else {
                st = TS_SB;
            }
        }
        rfc_flush_data(data_buf, &data_len);
    }

    rfc_flush_data(data_buf, &data_len);

    /* 会话结束: 释放控制线, 波特率恢复默认 */
    esp_timer_stop(s_rfc_idle_timer);
    s_rfc_dtr = true;
    s_rfc_rts = true;
    target_apply_lines(true, true);
    uart_baud_restore();

    xSemaphoreTake(s_client_lock, portMAX_DELAY);
    if (s_client_fd == fd) {
        s_client_fd = -1;
        s_client_rfc2217 = false;
    }
    xSemaphoreGive(s_client_lock);
    close(fd);

    vTaskDelete(NULL);
}

static void rfc2217_server_task(void *arg)
{
    int listen_fd = create_listen_socket(RFC2217_PORT);
    ESP_LOGI(TAG, "rfc2217 port %u listening", (unsigned)RFC2217_PORT);

    for (;;) {
        struct sockaddr_in peer;
        socklen_t peer_len = sizeof(peer);

        int fd = accept(listen_fd, (struct sockaddr *)&peer, &peer_len);
        if (fd < 0) {
            if (errno != EINTR) {
                ESP_LOGW(TAG, "rfc2217 accept failed, errno=%d", errno);
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            continue;
        }

        tune_socket(fd, 1000);

        xSemaphoreTake(s_client_lock, portMAX_DELAY);
        if (s_client_fd >= 0) {
            ESP_LOGW(TAG, "new rfc2217 client replaces the previous connection");
            shutdown(s_client_fd, SHUT_RDWR);
        }
        s_client_fd = fd;
        s_client_rfc2217 = true;
        xSemaphoreGive(s_client_lock);

        ESP_LOGI(TAG, "rfc2217 client from %s", inet_ntoa(peer.sin_addr));

        if (xTaskCreate(rfc2217_client_task, "rfc2217_cli", 5120,
                        (void *)(intptr_t)fd, 8, NULL) != pdPASS) {
            ESP_LOGE(TAG, "failed to create rfc2217 client task");
            xSemaphoreTake(s_client_lock, portMAX_DELAY);
            if (s_client_fd == fd) {
                s_client_fd = -1;
                s_client_rfc2217 = false;
            }
            xSemaphoreGive(s_client_lock);
            close(fd);
        }
    }
}

static void rfc2217_init(void)
{
    const esp_timer_create_args_t args = {
        .callback = rfc2217_idle_timer_cb,
        .arg = NULL,
        .name = "rfc_idle",
    };
    ESP_ERROR_CHECK(esp_timer_create(&args, &s_rfc_idle_timer));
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
    rfc2217_init();
    uart_bridge_init();
    wifi_start();

    xTaskCreate(uart_to_tcp_task, "uart_tcp", 4096, NULL, 10, NULL);
    xTaskCreate(data_server_task, "data_srv", 4096, NULL, 6, NULL);
    xTaskCreate(rfc2217_server_task, "rfc2217_srv", 4096, NULL, 6, NULL);
    xTaskCreate(ctrl_server_task, "ctrl_srv", 4096, NULL, 5, NULL);

    xEventGroupWaitBits(s_wifi_events, WIFI_CONNECTED_BIT,
                        pdFALSE, pdTRUE, portMAX_DELAY);

    /* mDNS 放在 app_main 里初始化, 避免占用系统事件任务的栈 */
#if CONFIG_AIRFLASH_MDNS
    mdns_start_once();
#endif

    ESP_LOGI(TAG, "ready: data=%s:%u ctrl=%s:%u rfc2217=%s:%u",
             s_ip, (unsigned)DATA_PORT, s_ip, (unsigned)CTRL_PORT,
             s_ip, (unsigned)RFC2217_PORT);
}