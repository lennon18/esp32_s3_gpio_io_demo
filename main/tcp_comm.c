#include "tcp_comm.h"

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdatomic.h>
#include <string.h>
#include <unistd.h>

#include "app_config.h"
#include "cJSON.h"
#include "door_status.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "lwip/tcp.h"
#include "wifi_sta.h"

static const char *TAG = "tcp_comm";

#define TCP_PROTOCOL_VERSION 1
#define TCP_COMMAND_MAX_PAYLOAD 256
#define TCP_TX_FRAME_MAX_LEN 384
#define TCP_RX_CHUNK_SIZE 256
#define TCP_TX_QUEUE_LENGTH 16
#define TCP_TASK_STACK 7168
#define TCP_TASK_PRIORITY 5
#define TCP_STATUS_TASK_STACK 4096
#define TCP_STATUS_TASK_PRIORITY 5
#define TCP_STATUS_POLL_MS 100
#define TCP_SOCKET_POLL_MS 20
#define TCP_CONNECT_TIMEOUT_MS 3000
#define TCP_SEND_TIMEOUT_MS 200
#define TCP_KEEPALIVE_IDLE_SECONDS 5
#define TCP_KEEPALIVE_INTERVAL_SECONDS 2
#define TCP_KEEPALIVE_COUNT 3

typedef struct {
    uint32_t generation;
    size_t length;
    char data[TCP_TX_FRAME_MAX_LEN];
} tcp_tx_frame_t;

typedef struct {
    char data[TCP_COMMAND_MAX_PAYLOAD + 1];
    size_t length;
    bool discarding;
} tcp_rx_state_t;

static tcp_command_callback_t s_command_callback;
static QueueHandle_t s_tx_queue;
static atomic_bool s_connected = ATOMIC_VAR_INIT(false);
static atomic_bool s_force_status_publish = ATOMIC_VAR_INIT(false);
static atomic_bool s_disconnect_requested = ATOMIC_VAR_INIT(false);
static atomic_uint_fast32_t s_connection_generation = ATOMIC_VAR_INIT(0);
static bool s_started;

static void add_message_header(cJSON *root, const char *type)
{
    const app_config_t *config = app_config_get();
    cJSON_AddStringToObject(root, "type", type);
    cJSON_AddNumberToObject(root, "protocol_version", TCP_PROTOCOL_VERSION);
    cJSON_AddStringToObject(root, "device_id", config->device_id);
}

static void add_fault_array(cJSON *root, uint32_t faults)
{
    cJSON *array = cJSON_AddArrayToObject(root, "fault");
    if (array == NULL) {
        return;
    }

    const door_fault_t known_faults[] = {
        DOOR_FAULT_LIMIT_CONFLICT,
        DOOR_FAULT_OPEN_TIMEOUT,
        DOOR_FAULT_CLOSE_TIMEOUT,
        DOOR_FAULT_OVERCURRENT,
        DOOR_FAULT_ANTI_PINCH,
        DOOR_FAULT_ESTOP_ACTIVE,
        DOOR_FAULT_SAFETY_UNAVAILABLE,
    };

    for (size_t i = 0;
         i < sizeof(known_faults) / sizeof(known_faults[0]);
         ++i) {
        if ((faults & (uint32_t)known_faults[i]) != 0U) {
            cJSON_AddItemToArray(
                array,
                cJSON_CreateString(door_fault_name(known_faults[i])));
        }
    }
}

static bool queue_json(cJSON *root, bool reply_is_critical)
{
    if (root == NULL) {
        return false;
    }

    char *payload = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (payload == NULL) {
        ESP_LOGE(TAG, "JSON allocation failed");
        return false;
    }

    bool queued = false;
    size_t payload_length = strlen(payload);
    if (!atomic_load(&s_connected) || s_tx_queue == NULL) {
        queued = false;
    } else if (payload_length + 1U > TCP_TX_FRAME_MAX_LEN) {
        ESP_LOGE(TAG,
                 "outgoing frame is too large: %u bytes",
                 (unsigned)payload_length);
    } else {
        tcp_tx_frame_t frame = {
            .generation = (uint32_t)atomic_load(&s_connection_generation),
            .length = payload_length + 1U,
        };
        memcpy(frame.data, payload, payload_length);
        frame.data[payload_length] = '\n';
        queued = xQueueSendToBack(s_tx_queue, &frame, 0) == pdTRUE;
        if (!queued) {
            ESP_LOGE(TAG, "outgoing TCP queue is full");
        }
    }

    cJSON_free(payload);
    if (!queued && reply_is_critical && atomic_load(&s_connected)) {
        /* 不能静默丢失命令回执；断开后由机器人用相同 cmd_id 重试。 */
        atomic_store(&s_disconnect_requested, true);
    }
    return queued;
}

static cJSON *create_status_json(const door_status_snapshot_t *status)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }

    add_message_header(root, "status");
    cJSON_AddStringToObject(root,
                            "left",
                            door_position_name(status->left));
    cJSON_AddStringToObject(root,
                            "right",
                            door_position_name(status->right));
    cJSON_AddStringToObject(root,
                            "motor",
                            door_motor_state_name(status->motor));
    add_fault_array(root, status->faults);
    return root;
}

static cJSON *create_fault_json(const door_status_snapshot_t *status)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }

    add_message_header(root, "fault");
    cJSON_AddStringToObject(root,
                            "left",
                            door_position_name(status->left));
    cJSON_AddStringToObject(root,
                            "right",
                            door_position_name(status->right));
    add_fault_array(root, status->faults);
    return root;
}

static bool publish_status_snapshot(const door_status_snapshot_t *status)
{
    return queue_json(create_status_json(status), false);
}

static bool publish_fault_snapshot(const door_status_snapshot_t *status)
{
    return queue_json(create_fault_json(status), false);
}

void tcp_comm_publish_reply(const char *cmd_id,
                            const char *stage,
                            const char *code)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        if (atomic_load(&s_connected)) {
            atomic_store(&s_disconnect_requested, true);
        }
        return;
    }

    add_message_header(root, "reply");
    cJSON_AddStringToObject(root, "cmd_id", cmd_id != NULL ? cmd_id : "");
    cJSON_AddStringToObject(root, "stage", stage != NULL ? stage : "failed");
    cJSON_AddStringToObject(root,
                            "code",
                            code != NULL ? code : "INTERNAL_ERROR");
    queue_json(root, true);
}

void tcp_comm_publish_status_now(void)
{
    if (!atomic_load(&s_connected)) {
        atomic_store(&s_force_status_publish, true);
        return;
    }

    door_status_snapshot_t status;
    door_status_get(&status);
    if (publish_status_snapshot(&status)) {
        atomic_store(&s_force_status_publish, false);
    } else {
        atomic_store(&s_force_status_publish, true);
    }
}

bool tcp_comm_is_connected(void)
{
    return atomic_load(&s_connected);
}

static void status_report_task(void *arg)
{
    (void)arg;
    const app_config_t *config = app_config_get();

    uint32_t last_revision = 0;
    uint32_t last_faults = UINT32_MAX;
    uint32_t observed_generation = UINT32_MAX;
    TickType_t last_periodic_publish = 0;

    while (1) {
        if (atomic_load(&s_connected)) {
            uint32_t generation =
                (uint32_t)atomic_load(&s_connection_generation);
            if (generation != observed_generation) {
                observed_generation = generation;
                last_revision = 0;
                last_faults = UINT32_MAX;
                last_periodic_publish = 0;
            }

            door_status_snapshot_t status;
            door_status_get(&status);
            TickType_t now = xTaskGetTickCount();

            bool changed = status.revision != last_revision;
            bool periodic =
                (now - last_periodic_publish) >=
                pdMS_TO_TICKS(config->tcp_status_interval_ms);

            if (atomic_load(&s_force_status_publish) ||
                changed ||
                periodic) {
                if (publish_status_snapshot(&status)) {
                    last_revision = status.revision;
                    last_periodic_publish = now;
                    atomic_store(&s_force_status_publish, false);
                }
            }

            if (status.faults != last_faults &&
                publish_fault_snapshot(&status)) {
                last_faults = status.faults;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(TCP_STATUS_POLL_MS));
    }
}

/* 返回 1=就绪，0=超时/中断，-1=socket 错误。 */
static int wait_for_socket(int socket_fd,
                           bool wait_for_read,
                           uint32_t timeout_ms)
{
    fd_set read_set;
    fd_set write_set;
    fd_set error_set;
    FD_ZERO(&read_set);
    FD_ZERO(&write_set);
    FD_ZERO(&error_set);
    if (wait_for_read) {
        FD_SET(socket_fd, &read_set);
    } else {
        FD_SET(socket_fd, &write_set);
    }
    FD_SET(socket_fd, &error_set);

    struct timeval timeout = {
        .tv_sec = (time_t)(timeout_ms / 1000U),
        .tv_usec = (suseconds_t)((timeout_ms % 1000U) * 1000U),
    };
    int selected = select(socket_fd + 1,
                          wait_for_read ? &read_set : NULL,
                          wait_for_read ? NULL : &write_set,
                          &error_set,
                          &timeout);
    if (selected < 0) {
        return errno == EINTR ? 0 : -1;
    }
    if (selected == 0) {
        return 0;
    }
    return FD_ISSET(socket_fd, &error_set) ? -1 : 1;
}

static bool send_all(int socket_fd, const char *data, size_t length)
{
    size_t sent_total = 0;
    TickType_t deadline =
        xTaskGetTickCount() + pdMS_TO_TICKS(TCP_SEND_TIMEOUT_MS);

    while (sent_total < length) {
        TickType_t now = xTaskGetTickCount();
        if ((int32_t)(deadline - now) <= 0) {
            ESP_LOGW(TAG, "TCP send deadline exceeded");
            return false;
        }

        uint32_t remaining_ms =
            (uint32_t)pdTICKS_TO_MS(deadline - now);
        int socket_ready =
            wait_for_socket(socket_fd, false, remaining_ms);
        if (socket_ready < 0) {
            ESP_LOGW(TAG, "TCP socket write wait failed: errno=%d", errno);
            return false;
        }
        if (socket_ready == 0) {
            continue;
        }

        ssize_t sent = send(socket_fd,
                            data + sent_total,
                            length - sent_total,
                            0);
        if (sent > 0) {
            sent_total += (size_t)sent;
            continue;
        }
        if (sent < 0 && (errno == EINTR ||
                         errno == EAGAIN ||
                         errno == EWOULDBLOCK)) {
            continue;
        }

        ESP_LOGW(TAG, "TCP send failed: errno=%d", errno);
        return false;
    }

    return true;
}

static bool flush_tx_queue(int socket_fd, uint32_t generation)
{
    tcp_tx_frame_t frame;
    while (xQueueReceive(s_tx_queue, &frame, 0) == pdTRUE) {
        if (frame.generation != generation) {
            continue;
        }
        if (!send_all(socket_fd, frame.data, frame.length)) {
            return false;
        }
    }
    return true;
}

static bool send_online_message(int socket_fd)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return false;
    }

    add_message_header(root, "online");
    cJSON_AddBoolToObject(root, "online", true);
    char *payload = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (payload == NULL) {
        return false;
    }

    size_t payload_length = strlen(payload);
    bool sent = payload_length + 1U <= TCP_TX_FRAME_MAX_LEN;
    if (sent) {
        char frame[TCP_TX_FRAME_MAX_LEN];
        memcpy(frame, payload, payload_length);
        frame[payload_length] = '\n';
        sent = send_all(socket_fd, frame, payload_length + 1U);
    }
    cJSON_free(payload);
    return sent;
}

static bool configure_connected_socket(int socket_fd)
{
    int enabled = 1;
    int keep_idle = TCP_KEEPALIVE_IDLE_SECONDS;
    int keep_interval = TCP_KEEPALIVE_INTERVAL_SECONDS;
    int keep_count = TCP_KEEPALIVE_COUNT;

    if (setsockopt(socket_fd,
                   IPPROTO_TCP,
                   TCP_NODELAY,
                   &enabled,
                   sizeof(enabled)) != 0 ||
        setsockopt(socket_fd,
                   SOL_SOCKET,
                   SO_KEEPALIVE,
                   &enabled,
                   sizeof(enabled)) != 0 ||
        setsockopt(socket_fd,
                   IPPROTO_TCP,
                   TCP_KEEPIDLE,
                   &keep_idle,
                   sizeof(keep_idle)) != 0 ||
        setsockopt(socket_fd,
                   IPPROTO_TCP,
                   TCP_KEEPINTVL,
                   &keep_interval,
                   sizeof(keep_interval)) != 0 ||
        setsockopt(socket_fd,
                   IPPROTO_TCP,
                   TCP_KEEPCNT,
                   &keep_count,
                   sizeof(keep_count)) != 0) {
        ESP_LOGW(TAG, "TCP socket option failed: errno=%d", errno);
        return false;
    }
    return true;
}

static int connect_to_server(void)
{
    const app_config_t *config = app_config_get();
    char port[6];
    snprintf(port, sizeof(port), "%lu", (unsigned long)config->tcp_server_port);

    struct addrinfo hints = {
        .ai_family = AF_INET,
        .ai_socktype = SOCK_STREAM,
        .ai_protocol = IPPROTO_TCP,
    };
    struct addrinfo *addresses = NULL;
    int lookup_result = getaddrinfo(config->tcp_server_host,
                                    port,
                                    &hints,
                                    &addresses);
    if (lookup_result != 0 || addresses == NULL) {
        ESP_LOGW(TAG,
                 "TCP server address resolution failed: host=%s, error=%d",
                 config->tcp_server_host,
                 lookup_result);
        return -1;
    }

    int connected_socket = -1;
    for (const struct addrinfo *address = addresses;
         address != NULL;
         address = address->ai_next) {
        int socket_fd = socket(address->ai_family,
                               address->ai_socktype,
                               address->ai_protocol);
        if (socket_fd < 0) {
            continue;
        }

        int flags = fcntl(socket_fd, F_GETFL, 0);
        if (flags < 0 ||
            fcntl(socket_fd, F_SETFL, flags | O_NONBLOCK) < 0) {
            close(socket_fd);
            continue;
        }

        int result = connect(socket_fd,
                             address->ai_addr,
                             address->ai_addrlen);
        if (result != 0 && errno != EINPROGRESS &&
            errno != EWOULDBLOCK) {
            close(socket_fd);
            continue;
        }

        if (result != 0) {
            if (wait_for_socket(socket_fd,
                                false,
                                TCP_CONNECT_TIMEOUT_MS) <= 0) {
                close(socket_fd);
                continue;
            }

            int socket_error = 0;
            socklen_t error_length = sizeof(socket_error);
            if (getsockopt(socket_fd,
                           SOL_SOCKET,
                           SO_ERROR,
                           &socket_error,
                           &error_length) != 0 ||
                socket_error != 0) {
                close(socket_fd);
                continue;
            }
        }

        if (!configure_connected_socket(socket_fd)) {
            close(socket_fd);
            continue;
        }

        connected_socket = socket_fd;
        break;
    }

    freeaddrinfo(addresses);
    return connected_socket;
}

static bool handle_complete_command_line(int socket_fd,
                                         uint32_t generation,
                                         tcp_rx_state_t *state)
{
    while (state->length > 0 &&
           state->data[state->length - 1U] == '\r') {
        state->length--;
    }

    if (state->discarding) {
        ESP_LOGW(TAG, "oversized or invalid TCP command frame rejected");
        tcp_comm_publish_reply("", "rejected", "INVALID_FRAME");
    } else if (state->length > 0 && s_command_callback != NULL) {
        state->data[state->length] = '\0';
        s_command_callback(state->data, state->length);
    }

    state->length = 0;
    state->discarding = false;
    return flush_tx_queue(socket_fd, generation);
}

static bool process_received_bytes(int socket_fd,
                                   uint32_t generation,
                                   tcp_rx_state_t *state,
                                   const char *data,
                                   size_t length)
{
    for (size_t i = 0; i < length; ++i) {
        unsigned char byte = (unsigned char)data[i];
        if (byte == '\n') {
            if (!handle_complete_command_line(socket_fd,
                                              generation,
                                              state)) {
                return false;
            }
            continue;
        }

        if (state->discarding) {
            continue;
        }
        if (byte == '\0' ||
            state->length >= TCP_COMMAND_MAX_PAYLOAD) {
            state->discarding = true;
            continue;
        }
        state->data[state->length++] = (char)byte;
    }

    return true;
}

static void wait_before_reconnect(uint32_t reconnect_ms)
{
    uint32_t waited_ms = 0;
    while (waited_ms < reconnect_ms && wifi_sta_is_connected()) {
        uint32_t delay_ms = reconnect_ms - waited_ms;
        if (delay_ms > 100U) {
            delay_ms = 100U;
        }
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
        waited_ms += delay_ms;
    }
}

static void tcp_client_task(void *arg)
{
    (void)arg;
    const app_config_t *config = app_config_get();

    while (1) {
        if (!wifi_sta_is_connected()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        int socket_fd = connect_to_server();
        if (socket_fd < 0) {
            ESP_LOGW(TAG,
                     "TCP connect failed: server=%s:%lu; retrying",
                     config->tcp_server_host,
                     (unsigned long)config->tcp_server_port);
            wait_before_reconnect(config->tcp_reconnect_ms);
            continue;
        }

        atomic_store(&s_connected, false);
        atomic_store(&s_disconnect_requested, false);
        xQueueReset(s_tx_queue);
        uint32_t generation =
            (uint32_t)atomic_fetch_add(&s_connection_generation, 1U) + 1U;

        if (!send_online_message(socket_fd)) {
            ESP_LOGW(TAG, "TCP online message failed; reconnecting");
            shutdown(socket_fd, SHUT_RDWR);
            close(socket_fd);
            wait_before_reconnect(config->tcp_reconnect_ms);
            continue;
        }

        atomic_store(&s_connected, true);
        atomic_store(&s_force_status_publish, true);
        tcp_comm_publish_status_now();
        ESP_LOGI(TAG,
                 "robot TCP channel ready: server=%s:%lu, device_id=%s",
                 config->tcp_server_host,
                 (unsigned long)config->tcp_server_port,
                 config->device_id);

        tcp_rx_state_t rx_state = {0};
        bool connection_healthy = flush_tx_queue(socket_fd, generation);
        while (connection_healthy && wifi_sta_is_connected() &&
               !atomic_load(&s_disconnect_requested)) {
            if (!flush_tx_queue(socket_fd, generation)) {
                connection_healthy = false;
                break;
            }

            int read_ready = wait_for_socket(socket_fd,
                                             true,
                                             TCP_SOCKET_POLL_MS);
            if (read_ready == 0) {
                continue;
            }
            if (read_ready < 0) {
                ESP_LOGW(TAG, "TCP socket read wait failed: errno=%d", errno);
                connection_healthy = false;
                break;
            }

            char received[TCP_RX_CHUNK_SIZE];
            ssize_t received_length = recv(socket_fd,
                                           received,
                                           sizeof(received),
                                           0);
            if (received_length == 0) {
                ESP_LOGW(TAG, "robot TCP server closed the connection");
                connection_healthy = false;
                break;
            }
            if (received_length < 0) {
                if (errno == EINTR || errno == EAGAIN ||
                    errno == EWOULDBLOCK) {
                    continue;
                }
                ESP_LOGW(TAG, "TCP receive failed: errno=%d", errno);
                connection_healthy = false;
                break;
            }

            connection_healthy = process_received_bytes(
                socket_fd,
                generation,
                &rx_state,
                received,
                (size_t)received_length);
        }

        atomic_store(&s_connected, false);
        shutdown(socket_fd, SHUT_RDWR);
        close(socket_fd);
        xQueueReset(s_tx_queue);
        atomic_store(&s_force_status_publish, true);
        ESP_LOGW(TAG, "robot TCP channel disconnected; automatic reconnect enabled");
        wait_before_reconnect(config->tcp_reconnect_ms);
    }
}

void tcp_comm_start(tcp_command_callback_t command_callback)
{
    const app_config_t *config = app_config_get();
    s_command_callback = command_callback;

    if (s_started) {
        return;
    }
    if (config->tcp_server_host[0] == '\0') {
        ESP_LOGW(TAG,
                 "TCP server address is empty; robot command channel is disabled");
        return;
    }

    s_tx_queue = xQueueCreate(TCP_TX_QUEUE_LENGTH,
                              sizeof(tcp_tx_frame_t));
    ESP_ERROR_CHECK(s_tx_queue == NULL ? ESP_ERR_NO_MEM : ESP_OK);

    BaseType_t status_created = xTaskCreate(status_report_task,
                                            "tcp_status",
                                            TCP_STATUS_TASK_STACK,
                                            NULL,
                                            TCP_STATUS_TASK_PRIORITY,
                                            NULL);
    ESP_ERROR_CHECK(status_created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    BaseType_t client_created = xTaskCreate(tcp_client_task,
                                            "tcp_client",
                                            TCP_TASK_STACK,
                                            NULL,
                                            TCP_TASK_PRIORITY,
                                            NULL);
    ESP_ERROR_CHECK(client_created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    s_started = true;
    ESP_LOGI(TAG,
             "TCP client started: server=%s:%lu, device_id=%s",
             config->tcp_server_host,
             (unsigned long)config->tcp_server_port,
             config->device_id);
}
