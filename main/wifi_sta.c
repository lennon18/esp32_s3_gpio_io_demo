#include "wifi_sta.h"

#include <stdatomic.h>
#include <stdint.h>
#include <string.h>

#include "app_config.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"

/*
 * WiFi STA 模式：
 * ESP32-S3 作为客户端连接路由器，连接成功后串口会打印 IP。
 * WiFi 名称和密码在 idf.py menuconfig 里配置：
 * Door Controller Network and Safety Configuration -> WiFi SSID / WiFi password
 *
 * 这个文件只负责联网，不直接控制电机。
 * TCP 通信模块和其他网络服务可以调用 wifi_sta_is_connected() 判断网络是否可用。
 */

static const char *TAG = "wifi_sta";

/* 当前连续重连次数，只用于日志；程序不会因超过次数而停止重连。 */
static uint32_t s_retry_num;

/* 防止 wifi_sta_start() 被重复调用后重复初始化 WiFi 驱动。 */
static bool s_started;

static esp_timer_handle_t s_reconnect_timer;

/* 当前连接状态。拿到 IP 后为 true，断开连接后为 false。 */
static atomic_bool s_connected = ATOMIC_VAR_INIT(false);

static uint32_t reconnect_delay_ms(uint32_t retry)
{
    if (retry <= 1U) {
        return 1000U;
    }
    if (retry == 2U) {
        return 2000U;
    }
    if (retry == 3U) {
        return 5000U;
    }
    if (retry <= 5U) {
        return 10000U;
    }
    return 30000U;
}

static void wifi_reconnect_timer_callback(void *arg)
{
    (void)arg;
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGW(TAG,
                 "scheduled esp_wifi_connect failed: %s",
                 esp_err_to_name(err));
        if (s_reconnect_timer != NULL &&
            !esp_timer_is_active(s_reconnect_timer)) {
            esp_timer_start_once(s_reconnect_timer, 5000U * 1000U);
        }
    }
}

static void schedule_wifi_reconnect(uint32_t delay_ms)
{
    if (s_reconnect_timer == NULL) {
        return;
    }
    if (esp_timer_is_active(s_reconnect_timer)) {
        esp_timer_stop(s_reconnect_timer);
    }

    esp_err_t err =
        esp_timer_start_once(s_reconnect_timer, (uint64_t)delay_ms * 1000U);
    if (err != ESP_OK) {
        ESP_LOGW(TAG,
                 "WiFi reconnect timer start failed: %s",
                 esp_err_to_name(err));
    }
}

/*
 * WiFi/IP 事件回调函数。
 *
 * ESP-IDF 的 WiFi 状态变化不是阻塞式返回，而是通过事件通知：
 * - WIFI_EVENT_STA_START：STA 已启动，可以调用 esp_wifi_connect() 开始连接。
 * - WIFI_EVENT_STA_DISCONNECTED：连接断开，持续自动重连。
 * - IP_EVENT_STA_GOT_IP：已经从路由器拿到 IP，说明 WiFi 可以使用。
 */
static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    (void)arg;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        /* WiFi 驱动启动完成后，主动连接配置好的路由器。 */
        ESP_LOGI(TAG, "WiFi STA started, connecting to router...");
        esp_wifi_connect();
        return;
    }

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        const app_config_t *config = app_config_get();
        const wifi_event_sta_disconnected_t *event =
            (const wifi_event_sta_disconnected_t *)event_data;

        atomic_store(&s_connected, false);
        if (s_retry_num < UINT32_MAX) {
            s_retry_num++;
        }

        /*
         * 正式运行时必须持续自动重连。
         * 为避免路由器长时间离线时刷满日志，只在首次和固定间隔打印警告。
         */
        if (s_retry_num == 1 ||
            s_retry_num % config->wifi_retry_log_interval == 0U) {
            ESP_LOGW(TAG,
                     "WiFi disconnected, reason=%d, retry=%lu (automatic reconnect remains enabled)",
                     event != NULL ? (int)event->reason : -1,
                     (unsigned long)s_retry_num);
        }

        uint32_t delay_ms = reconnect_delay_ms(s_retry_num);
        schedule_wifi_reconnect(delay_ms);
        if (s_retry_num == 1U ||
            s_retry_num % config->wifi_retry_log_interval == 0U) {
            ESP_LOGI(TAG,
                     "next WiFi reconnect attempt in %lu ms",
                     (unsigned long)delay_ms);
        }
        return;
    }

    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        /* 拿到 IP 后，TCP 客户端才能连接机器人电脑。 */
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;

        if (s_reconnect_timer != NULL &&
            esp_timer_is_active(s_reconnect_timer)) {
            esp_timer_stop(s_reconnect_timer);
        }
        s_retry_num = 0;
        atomic_store(&s_connected, true);
        ESP_LOGI(TAG, "WiFi connected, IP: " IPSTR, IP2STR(&event->ip_info.ip));
    }
}

/*
 * 启动 WiFi STA。
 *
 * 调用顺序：
 * 1. 检查 SSID 是否为空；
 * 2. 初始化 NVS、TCP/IP 网络层、事件循环；
 * 3. 创建默认 STA 网络接口；
 * 4. 初始化 WiFi 驱动并注册事件回调；
 * 5. 写入 SSID/密码，启动 STA 连接。
 */
void wifi_sta_start(void)
{
    app_config_init();
    const app_config_t *config = app_config_get();

    if (s_started) {
        return;
    }

    if (strlen(config->wifi_ssid) == 0) {
        /* SSID 为空时不启动 WiFi，避免程序一直重试一个空网络名。 */
        ESP_LOGW(TAG, "WiFi SSID is empty, skip WiFi start");
        ESP_LOGW(TAG, "Set it in idf.py menuconfig");
        return;
    }

    ESP_ERROR_CHECK(esp_netif_init());

    /*
     * 默认事件循环全局只能创建一次。
     * 如果以后别的模块已经创建过，这里允许 ESP_ERR_INVALID_STATE。
     */
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(err);
    }

    /* 创建默认 WiFi STA 网络接口，DHCP 客户端会通过它获取 IP。 */
    esp_netif_t *station = esp_netif_create_default_wifi_sta();
    ESP_ERROR_CHECK(station == NULL ? ESP_ERR_NO_MEM : ESP_OK);

    /* 使用 ESP-IDF 推荐的默认 WiFi 驱动配置。 */
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    const esp_timer_create_args_t reconnect_timer_args = {
        .callback = wifi_reconnect_timer_callback,
        .name = "wifi_reconnect",
    };
    ESP_ERROR_CHECK(esp_timer_create(&reconnect_timer_args,
                                     &s_reconnect_timer));

    /* 注册 WiFi 状态事件和获取 IP 事件。 */
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT,
                                               ESP_EVENT_ANY_ID,
                                               wifi_event_handler,
                                               NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT,
                                               IP_EVENT_STA_GOT_IP,
                                               wifi_event_handler,
                                               NULL));

    wifi_config_t wifi_config = {0};

    /*
     * 把 menuconfig 里配置的 WiFi 名称和密码复制到 ESP-IDF 的配置结构体。
     * 固定长度字段允许合法的 32 字节 SSID 和 64 字节十六进制 PSK。
     */
    size_t ssid_length = strnlen(config->wifi_ssid,
                                 sizeof(config->wifi_ssid));
    size_t password_length = strnlen(config->wifi_password,
                                     sizeof(config->wifi_password));
    memcpy(wifi_config.sta.ssid, config->wifi_ssid, ssid_length);
    memcpy(wifi_config.sta.password,
           config->wifi_password,
           password_length);

    /*
     * password 为空时允许连接开放网络；普通家用路由器一般使用 WPA/WPA2/WPA3。
     * ESP32-S3 只支持 2.4GHz WiFi，不支持 5GHz-only 网络。
     */
    wifi_config.sta.threshold.authmode =
        strlen(config->wifi_password) == 0 ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;

    /* 兼容部分 WPA3 路由器；普通 WPA2 路由器也可以正常连接。 */
    wifi_config.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    /* 设置为 STA 模式并启动，启动后会触发 WIFI_EVENT_STA_START 事件。 */
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    s_started = true;
    ESP_LOGI(TAG, "WiFi config loaded, SSID: %s", config->wifi_ssid);
}

bool wifi_sta_is_connected(void)
{
    /* 只反映是否已经拿到 IP，不代表机器人 TCP 服务一定已经连接。 */
    return atomic_load(&s_connected);
}
