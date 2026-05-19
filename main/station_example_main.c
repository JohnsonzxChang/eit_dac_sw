/*
 * station_example_main.c — EIT DAC firmware (AD9959 + WiFi/UDP control)
 *
 * 启动顺序 / Startup sequence:
 *   1. NVS init (WiFi 需要)
 *   2. AD9959 init  → 通道 0 输出 1 Hz cosine (后续可被 UDP 命令改写)
 *   3. WiFi STA + 静态 IP, 阻塞最多 15 s
 *   4. UDP 控制服务器: 端口 5005
 *   5. 主循环心跳 + 周期性 announce 广播
 *
 * UDP 控制协议 / UDP control protocol (ASCII, line-oriented):
 *   "FREQ,<ch>,<hz>"      ch ∈ 1..4, hz 浮点 (Hz, 0..SYSCLK/2)
 *   "AMP,<ch>,<asf>"      ch ∈ 1..4, asf ∈ 0..1023 (10-bit ASF)
 *   "PHASE,<ch>,<pow>"    ch ∈ 1..4, pow ∈ 0..16383 (14-bit phase)
 *   "MUX,<n>"             n ∈ 0..23, A+B 同时选择第 n 路
 *   "MUXA,<n>"            n ∈ 0..23, 仅 MUX A 选择第 n 路
 *   "MUXB,<n>"            n ∈ 0..23, 仅 MUX B 选择第 n 路
 *   "SCAN"                启动 24 路扫描 (1 Hz)
 *   "STOP"                停止扫描
 *   响应 / Replies:        "OK,..." 或 "ERR,..."
 */

#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/sys.h"
#include <lwip/netdb.h>
#include "lwip/ip4_addr.h"

#include "ad9959.h"
#include "mux.h"

static const char *TAG = "eit_dac";

/* ---- WiFi 配置 (硬编码) ---- */
#define WIFI_SSID           "eeg"
#define WIFI_PASS           "zhangxu123"
#define WIFI_MAX_RETRY      10

/* ---- WiFi 事件组 ---- */
#define WIFI_CONNECTED_BIT  BIT0
#define WIFI_FAIL_BIT       BIT1

/* ---- UDP 配置 ---- */
#define UDP_PORT            5005
#define UDP_BUF_SIZE        128
#define PC_IP               "255.255.255.255"  /* 广播, PC 无需固定 IP */
#define PC_PORT             5006               /* PC 端监听此端口收 announce */

/* ---- DDS 通道数 ---- */
#define NUM_DDS_CHANNELS    4

/* ---- CSR 通道位掩码表, 索引 0..3 对应 CH1..CH4 ---- */
static const uint8_t CHANNEL_BIT[NUM_DDS_CHANNELS] = {
    AD9959_CSR_CH0, AD9959_CSR_CH1, AD9959_CSR_CH2, AD9959_CSR_CH3
};

/* ---- 当前通道状态 (用于 announce/调试日志) ---- */
static double   channel_freq[NUM_DDS_CHANNELS]  = {10000.0, 10000.0, 10000.0, 10000.0};
static uint16_t channel_amp [NUM_DDS_CHANNELS]  = {0, 0, 0, 0};
static uint16_t channel_phase[NUM_DDS_CHANNELS] = {0, 0, 0, 0};

/* ---- MUX 扫描状态 ---- */
static volatile bool mux_scanning = false;

/* ---- 全局变量 ---- */
static EventGroupHandle_t s_wifi_event_group;
static int s_retry_num = 0;

/* ================================================================
 *  AD9959 初始化 + 4 通道 10 kHz cosine 输出
 *
 *  幅度说明 / Amplitude note:
 *    V_peak = (ASF/1023) × I_FS × R19 / 2
 *    I_FS 由板上 RSET 电阻决定; R19=51Ω.
 *    典型 I_FS≈10mA → ASF=1023 时 V_peak≈0.255V (Vpp≈0.51V).
 *    若实测峰值为 V_m, 想要 0.5V 峰值:
 *      ASF_new = round(1023 × 0.5 / V_m)
 * ================================================================ */
static void dds_init_default_waveform(void)
{
    ESP_ERROR_CHECK(ad9959_init());

    /* SPI 链路自检: 写 CFTW0 → 读回比对 */
    esp_err_t test = ad9959_self_test();
    if (test != ESP_OK) {
        ESP_LOGE(TAG, "⚠ AD9959 self-test failed! 检查 SPI 接线 / PDC 是否接地");
    }

    /* 4 通道参数相同 → 用 CH_ALL 一次写入 */
    ESP_ERROR_CHECK(ad9959_select_channels(AD9959_CSR_CH_ALL));
    ESP_ERROR_CHECK(ad9959_set_frequency(channel_freq[0]));
    ESP_ERROR_CHECK(ad9959_set_amplitude(channel_amp[0]));
    ESP_ERROR_CHECK(ad9959_set_phase(channel_phase[0]));

    ESP_LOGI(TAG, "DDS default: 4-ch %.0f Hz, ASF=%u (静音; 通过 UDP 配置)",
             channel_freq[0], channel_amp[0]);
}

/* ================================================================
 *  向 PC 广播上线通知 (含自身 IP 和当前通道频率)
 *  保留 announce 机制以便 PC 端自动发现设备.
 * ================================================================ */
static void send_announce(void)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) return;

    int broadcast = 1;
    setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));

    esp_netif_ip_info_t ip_info;
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_get_ip_info(netif, &ip_info);

    char msg[160];
    int len = snprintf(msg, sizeof(msg),
        "HELLO,EIT_DAC," IPSTR ",%d,%.3f,%.3f,%.3f,%.3f",
        IP2STR(&ip_info.ip), UDP_PORT,
        channel_freq[0], channel_freq[1], channel_freq[2], channel_freq[3]);

    struct sockaddr_in dest = {
        .sin_family = AF_INET,
        .sin_port   = htons(PC_PORT),
    };
    inet_aton(PC_IP, &dest.sin_addr);

    sendto(sock, msg, len, 0, (struct sockaddr *)&dest, sizeof(dest));
    close(sock);

    ESP_LOGI(TAG, "Announce → %s:%d : %s", PC_IP, PC_PORT, msg);
}

/* ================================================================
 *  WiFi 事件处理
 * ================================================================ */
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_CONNECTED) {
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        ESP_LOGI(TAG, "WiFi L2 connected (static IP mode)");
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < WIFI_MAX_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGW(TAG, "WiFi disconnected, retry %d/%d", s_retry_num, WIFI_MAX_RETRY);
        } else {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
            ESP_LOGE(TAG, "WiFi connection failed after %d retries", WIFI_MAX_RETRY);
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

/* ================================================================
 *  静态 IP 配置 (Windows 11 热点网段 192.168.137.x)
 * ================================================================ */
#define STATIC_IP       "192.168.137.100"
#define STATIC_GW       "192.168.137.1"
#define STATIC_NETMASK  "255.255.255.0"

static void wifi_init_sta(void)
{
    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();

    ESP_ERROR_CHECK(esp_netif_dhcpc_stop(sta_netif));
    esp_netif_ip_info_t ip_info = {0};
    ip4addr_aton(STATIC_IP,      (ip4_addr_t *)&ip_info.ip);
    ip4addr_aton(STATIC_GW,      (ip4_addr_t *)&ip_info.gw);
    ip4addr_aton(STATIC_NETMASK, (ip4_addr_t *)&ip_info.netmask);
    ESP_ERROR_CHECK(esp_netif_set_ip_info(sta_netif, &ip_info));
    ESP_LOGI(TAG, "Static IP: %s  GW: %s", STATIC_IP, STATIC_GW);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t h_any_id;
    esp_event_handler_instance_t h_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, &h_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, &h_got_ip));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
            .sae_pwe_h2e = WPA3_SAE_PWE_BOTH,
            .sae_h2e_identifier = "",
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "WiFi STA: connecting to %s ...", WIFI_SSID);

    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
        WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
        pdFALSE, pdFALSE, pdMS_TO_TICKS(15000));

    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "Connected to %s with IP %s", WIFI_SSID, STATIC_IP);
        send_announce();
    } else if (bits & WIFI_FAIL_BIT) {
        ESP_LOGE(TAG, "Failed to connect to %s (DDS output continues)", WIFI_SSID);
    } else {
        ESP_LOGW(TAG, "WiFi timeout — DDS continues, retry in background.");
    }
}

/* ================================================================
 *  MUX 扫描任务 — A/B 两组同步, 1 Hz 逐个切换 24 路开关
 * ================================================================ */
static void mux_scan_task(void *pvParameters)
{
    ESP_LOGI(TAG, "MUX scan start: A+B 24 ch @ 1 Hz (loop)");
    int n = 0;
    while (mux_scanning) {
        muxa_select(n);
        muxb_select(n);
        ESP_LOGI(TAG, "MUX A+B → ch %d  (chip %d, sw %d)", n, n / 8, n % 8);
        vTaskDelay(pdMS_TO_TICKS(1000));
        n = (n + 1) % MUX_TOTAL_CH;
    }
    ESP_LOGI(TAG, "MUX scan stopped");
    vTaskDelete(NULL);
}

/* ================================================================
 *  UDP 命令处理 — 把单条命令字符串解析并下发到 AD9959
 *  Returns the reply that should be sent back to the client.
 * ================================================================ */
static void handle_udp_command(const char *cmd, char *reply, size_t reply_sz)
{
    int    ch  = 0;
    double hz  = 0;
    int    val = 0;

    if (sscanf(cmd, "FREQ,%d,%lf", &ch, &hz) == 2) {
        if (ch < 1 || ch > NUM_DDS_CHANNELS) {
            snprintf(reply, reply_sz, "ERR,CHANNEL");
            return;
        }
        int idx = ch - 1;
        esp_err_t err = ad9959_select_channels(CHANNEL_BIT[idx]);
        if (err == ESP_OK) err = ad9959_set_frequency(hz);
        if (err == ESP_OK) {
            channel_freq[idx] = hz;
            snprintf(reply, reply_sz, "OK,FREQ,%d,%.6f", ch, hz);
        } else {
            snprintf(reply, reply_sz, "ERR,DDS,%s", esp_err_to_name(err));
        }
    } else if (sscanf(cmd, "AMP,%d,%d", &ch, &val) == 2) {
        if (ch < 1 || ch > NUM_DDS_CHANNELS) {
            snprintf(reply, reply_sz, "ERR,CHANNEL"); return;
        }
        if (val < 0 || val > 1023) {
            snprintf(reply, reply_sz, "ERR,RANGE"); return;
        }
        int idx = ch - 1;
        esp_err_t err = ad9959_select_channels(CHANNEL_BIT[idx]);
        if (err == ESP_OK) err = ad9959_set_amplitude((uint16_t)val);
        if (err == ESP_OK) {
            channel_amp[idx] = (uint16_t)val;
            snprintf(reply, reply_sz, "OK,AMP,%d,%d", ch, val);
        } else {
            snprintf(reply, reply_sz, "ERR,DDS,%s", esp_err_to_name(err));
        }
    } else if (sscanf(cmd, "PHASE,%d,%d", &ch, &val) == 2) {
        if (ch < 1 || ch > NUM_DDS_CHANNELS) {
            snprintf(reply, reply_sz, "ERR,CHANNEL"); return;
        }
        if (val < 0 || val > 16383) {
            snprintf(reply, reply_sz, "ERR,RANGE"); return;
        }
        int idx = ch - 1;
        esp_err_t err = ad9959_select_channels(CHANNEL_BIT[idx]);
        if (err == ESP_OK) err = ad9959_set_phase((uint16_t)val);
        if (err == ESP_OK) {
            channel_phase[idx] = (uint16_t)val;
            snprintf(reply, reply_sz, "OK,PHASE,%d,%d", ch, val);
        } else {
            snprintf(reply, reply_sz, "ERR,DDS,%s", esp_err_to_name(err));
        }
    } else if (sscanf(cmd, "MUXA,%d", &val) == 1) {
        if (val < 0 || val >= MUX_TOTAL_CH) {
            snprintf(reply, reply_sz, "ERR,RANGE,0-%d", MUX_TOTAL_CH - 1); return;
        }
        muxa_select((uint8_t)val);
        snprintf(reply, reply_sz, "OK,MUXA,%d", val);
    } else if (sscanf(cmd, "MUXB,%d", &val) == 1) {
        if (val < 0 || val >= MUX_TOTAL_CH) {
            snprintf(reply, reply_sz, "ERR,RANGE,0-%d", MUX_TOTAL_CH - 1); return;
        }
        muxb_select((uint8_t)val);
        snprintf(reply, reply_sz, "OK,MUXB,%d", val);
    } else if (sscanf(cmd, "MUX,%d", &val) == 1) {
        if (val < 0 || val >= MUX_TOTAL_CH) {
            snprintf(reply, reply_sz, "ERR,RANGE,0-%d", MUX_TOTAL_CH - 1); return;
        }
        muxa_select((uint8_t)val);
        muxb_select((uint8_t)val);
        snprintf(reply, reply_sz, "OK,MUX,%d", val);
    } else if (strncmp(cmd, "SCAN", 4) == 0) {
        if (mux_scanning) {
            snprintf(reply, reply_sz, "ERR,SCAN_BUSY");
            return;
        }
        mux_scanning = true;
        xTaskCreate(mux_scan_task, "mux_scan", 2048, NULL, 3, NULL);
        snprintf(reply, reply_sz, "OK,SCAN,24,1Hz");
    } else if (strncmp(cmd, "STOP", 4) == 0) {
        mux_scanning = false;
        snprintf(reply, reply_sz, "OK,STOP");
    } else {
        snprintf(reply, reply_sz, "ERR,PARSE");
    }
}

/* ================================================================
 *  UDP 服务器任务
 * ================================================================ */
static void udp_server_task(void *pvParameters)
{
    char rx_buf[UDP_BUF_SIZE];
    char reply[64];
    struct sockaddr_in server_addr = {
        .sin_addr.s_addr = htonl(INADDR_ANY),
        .sin_family      = AF_INET,
        .sin_port        = htons(UDP_PORT),
    };

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "UDP socket creation failed: errno %d", errno);
        vTaskDelete(NULL); return;
    }
    if (bind(sock, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
        ESP_LOGE(TAG, "UDP bind failed: errno %d", errno);
        close(sock); vTaskDelete(NULL); return;
    }

    ESP_LOGI(TAG, "UDP server listening on port %d", UDP_PORT);

    while (1) {
        struct sockaddr_in client_addr;
        socklen_t addr_len = sizeof(client_addr);

        int len = recvfrom(sock, rx_buf, UDP_BUF_SIZE - 1, 0,
                           (struct sockaddr *)&client_addr, &addr_len);
        if (len < 0) {
            ESP_LOGE(TAG, "recvfrom failed: errno %d", errno);
            continue;
        }
        rx_buf[len] = '\0';
        ESP_LOGI(TAG, "UDP recv: \"%s\"", rx_buf);

        handle_udp_command(rx_buf, reply, sizeof(reply));
        sendto(sock, reply, strlen(reply), 0,
               (struct sockaddr *)&client_addr, addr_len);
        ESP_LOGI(TAG, "UDP reply: \"%s\"", reply);
    }

    close(sock);
    vTaskDelete(NULL);
}

/* ================================================================
 *  主入口 / Main entry
 * ================================================================ */
void app_main(void)
{
    /* 1. NVS — WiFi 需要 */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* 2. AD9959 + MUX 初始化 */
    dds_init_default_waveform();
    ESP_ERROR_CHECK(mux_init());

    /* 2b. 上电自动扫描 24 路开关 (1 Hz) */
    mux_scanning = true;
    xTaskCreate(mux_scan_task, "mux_scan", 2048, NULL, 3, NULL);

    /* 3. WiFi — 可能阻塞数秒, DDS 已在输出 */
    wifi_init_sta();

    /* 4. UDP 服务器 — Core 0, 低优先级 */
    xTaskCreatePinnedToCore(udp_server_task, "udp_srv", 4096, NULL, 2, NULL, 0);

    ESP_LOGI(TAG, "System running: AD9959 DDS + UDP control on port %d", UDP_PORT);

    /* 心跳日志 + 周期性 announce */
    for (;;) {
        ESP_LOGI(TAG, "freq: %.3f %.3f %.3f %.3f Hz",
                 channel_freq[0], channel_freq[1],
                 channel_freq[2], channel_freq[3]);

        esp_netif_ip_info_t ip_info;
        esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        if (netif && esp_netif_get_ip_info(netif, &ip_info) == ESP_OK
            && ip_info.ip.addr != 0) {
            send_announce();
        }
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}
