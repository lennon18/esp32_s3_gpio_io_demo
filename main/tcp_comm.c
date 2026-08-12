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
#include "comm_auth.h"
#include "door_status.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "lwip/tcp.h"
#include "wifi_sta.h"

static const char *TAG = "tcp_comm";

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
#define TCP_HEARTBEAT_INTERVAL_MS 10000
#define TCP_ALIVE_TIMEOUT_MS 30000
#define TCP_CONTROL_TYPE_HEARTBEAT "heartbeat"
#define TCP_CONTROL_TYPE_ALIVE "alive"
#define TCP_AUTH_TIMEOUT_MS 5000
#define TCP_AUTH_TYPE_HELLO "auth_hello"
#define TCP_AUTH_TYPE_CHALLENGE "auth_challenge"
#define TCP_AUTH_TYPE_RESPONSE "auth_response"
#define TCP_AUTH_TYPE_OK "auth_ok"
#define ROBOT_DISCOVERY_PAYLOAD "DISCOVER_ROBOT"
#define ROBOT_DISCOVERY_REPLY_TYPE "robot_master"
#define ROBOT_DISCOVERY_BACKOFF_INITIAL_MS 1000
#define ROBOT_DISCOVERY_BACKOFF_MAX_MS 10000
#define ROBOT_DISCOVERY_JITTER_MAX_MS 250
#define ROBOT_DISCOVERY_REPLY_TIMEOUT_MS 1000
#define ROBOT_DISCOVERY_PACKET_MAX 256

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

typedef struct {
    struct sockaddr_in address;
} robot_tcp_endpoint_t;

static tcp_command_callback_t s_command_callback;
static QueueHandle_t s_tx_queue;
static atomic_bool s_connected = ATOMIC_VAR_INIT(false);
static atomic_bool s_force_status_publish = ATOMIC_VAR_INIT(false);
static atomic_bool s_disconnect_requested = ATOMIC_VAR_INIT(false);
static atomic_uint_fast32_t s_connection_generation = ATOMIC_VAR_INIT(0);
static atomic_int s_state = ATOMIC_VAR_INIT(TCP_COMM_STATE_WAIT_WIFI);
static bool s_started;

static void set_state(tcp_comm_state_t state)
{
    atomic_store(&s_state, (int)state);
}

tcp_comm_state_t tcp_comm_get_state(void)
{
    return (tcp_comm_state_t)atomic_load(&s_state);
}

const char *tcp_comm_state_name(tcp_comm_state_t state)
{
    switch (state) {
    case TCP_COMM_STATE_WAIT_WIFI:
        return "wait_wifi";
    case TCP_COMM_STATE_AUTH_REQUIRED:
        return "auth_required";
    case TCP_COMM_STATE_DISCOVERING:
        return "discovering";
    case TCP_COMM_STATE_CONNECTING:
        return "connecting";
    case TCP_COMM_STATE_AUTHENTICATING:
        return "authenticating";
    case TCP_COMM_STATE_ONLINE:
        return "online";
    case TCP_COMM_STATE_RECONNECT_BACKOFF:
        return "reconnect_backoff";
    default:
        return "unknown";
    }
}

static bool add_message_type(cJSON *root, const char *type)
{
    return root != NULL && type != NULL &&
           cJSON_AddStringToObject(root, "type", type) != NULL;
}

static const char *protocol_position_name(door_position_t position)
{
    return position == DOOR_POSITION_OPEN
               ? "opened"
               : door_position_name(position);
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

    if (!add_message_type(root, "status")) {
        cJSON_Delete(root);
        return NULL;
    }
    cJSON_AddStringToObject(root,
                            "left",
                            protocol_position_name(status->left));
    cJSON_AddStringToObject(root,
                            "right",
                            protocol_position_name(status->right));
    cJSON_AddBoolToObject(root,
                          "right_enabled",
                          app_config_get()->right_door_enabled);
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

    if (!add_message_type(root, "fault")) {
        cJSON_Delete(root);
        return NULL;
    }
    cJSON_AddStringToObject(root,
                            "left",
                            protocol_position_name(status->left));
    cJSON_AddStringToObject(root,
                            "right",
                            protocol_position_name(status->right));
    cJSON_AddBoolToObject(root,
                          "right_enabled",
                          app_config_get()->right_door_enabled);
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

void tcp_comm_publish_command_state(const char *cmd_id,
                                    const char *state)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        if (atomic_load(&s_connected)) {
            atomic_store(&s_disconnect_requested, true);
        }
        return;
    }

    if (cJSON_AddStringToObject(root,
                                "cmd_id",
                                cmd_id != NULL ? cmd_id : "") == NULL ||
        cJSON_AddStringToObject(root,
                                "state",
                                state != NULL ? state : "fault") == NULL) {
        cJSON_Delete(root);
        if (atomic_load(&s_connected)) {
            atomic_store(&s_disconnect_requested, true);
        }
        return;
    }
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

static bool send_direct_json(int socket_fd, cJSON *root)
{
    if (root == NULL) {
        return false;
    }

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

static bool send_online_message(int socket_fd)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return false;
    }

    if (!add_message_type(root, "online")) {
        cJSON_Delete(root);
        return false;
    }
    cJSON_AddBoolToObject(root, "online", true);
    return send_direct_json(socket_fd, root);
}

static bool send_control_message(int socket_fd, const char *type)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return false;
    }

    if (!add_message_type(root, type)) {
        cJSON_Delete(root);
        return false;
    }
    return send_direct_json(socket_fd, root);
}

static bool receive_line_until(int socket_fd,
                               TickType_t deadline,
                               char *output,
                               size_t output_size,
                               size_t *output_length)
{
    if (output == NULL || output_size < 2U || output_length == NULL) {
        return false;
    }

    size_t length = 0;
    while ((int32_t)(deadline - xTaskGetTickCount()) > 0) {
        TickType_t remaining_ticks = deadline - xTaskGetTickCount();
        uint32_t remaining_ms = (uint32_t)pdTICKS_TO_MS(remaining_ticks);
        if (remaining_ms > 100U) {
            remaining_ms = 100U;
        }
        if (remaining_ms == 0U) {
            remaining_ms = 1U;
        }

        int ready = wait_for_socket(socket_fd, true, remaining_ms);
        if (ready < 0) {
            return false;
        }
        if (ready == 0) {
            continue;
        }

        char chunk[128];
        ssize_t received = recv(socket_fd, chunk, sizeof(chunk), 0);
        if (received <= 0) {
            if (received < 0 &&
                (errno == EINTR || errno == EAGAIN ||
                 errno == EWOULDBLOCK)) {
                continue;
            }
            return false;
        }

        for (ssize_t i = 0; i < received; ++i) {
            unsigned char byte = (unsigned char)chunk[i];
            if (byte == '\n') {
                while (length > 0U && output[length - 1U] == '\r') {
                    length--;
                }
                if (length == 0U) {
                    continue;
                }
                output[length] = '\0';
                *output_length = length;
                return true;
            }
            if (byte == '\0' || length + 1U >= output_size) {
                return false;
            }
            output[length++] = (char)byte;
        }
    }
    return false;
}

static cJSON *parse_exact_object(const char *data, size_t length)
{
    const char *parse_end = NULL;
    cJSON *root = cJSON_ParseWithLengthOpts(data,
                                            length,
                                            &parse_end,
                                            false);
    if (root == NULL || !cJSON_IsObject(root)) {
        cJSON_Delete(root);
        return NULL;
    }
    while (parse_end != NULL && parse_end < data + length &&
           (*parse_end == ' ' || *parse_end == '\t' ||
            *parse_end == '\r' || *parse_end == '\n')) {
        parse_end++;
    }
    if (parse_end != data + length) {
        cJSON_Delete(root);
        return NULL;
    }
    return root;
}

static bool send_auth_message(int socket_fd,
                              const char *type,
                              const char *name1,
                              const char *value1,
                              const char *name2,
                              const char *value2)
{
    cJSON *root = cJSON_CreateObject();
    if (!add_message_type(root, type) ||
        (name1 != NULL &&
         cJSON_AddStringToObject(root, name1, value1) == NULL) ||
        (name2 != NULL &&
         cJSON_AddStringToObject(root, name2, value2) == NULL)) {
        cJSON_Delete(root);
        return false;
    }
    return send_direct_json(socket_fd, root);
}

static bool authenticate_robot_master(int socket_fd)
{
    const app_config_t *config = app_config_get();
    char client_nonce[COMM_AUTH_NONCE_HEX_LEN + 1];
    if (!comm_auth_generate_nonce(client_nonce) ||
        !send_auth_message(socket_fd,
                           TCP_AUTH_TYPE_HELLO,
                           "client_nonce",
                           client_nonce,
                           NULL,
                           NULL)) {
        return false;
    }

    TickType_t deadline =
        xTaskGetTickCount() + pdMS_TO_TICKS(TCP_AUTH_TIMEOUT_MS);
    char frame[TCP_COMMAND_MAX_PAYLOAD + 1];
    size_t frame_length = 0;
    if (!receive_line_until(socket_fd,
                            deadline,
                            frame,
                            sizeof(frame),
                            &frame_length)) {
        ESP_LOGW(TAG, "authentication challenge timeout");
        return false;
    }

    cJSON *challenge = parse_exact_object(frame, frame_length);
    const cJSON *type = challenge != NULL
                            ? cJSON_GetObjectItemCaseSensitive(challenge,
                                                               "type")
                            : NULL;
    const cJSON *echoed_client_nonce =
        challenge != NULL
            ? cJSON_GetObjectItemCaseSensitive(challenge, "client_nonce")
            : NULL;
    const cJSON *server_nonce =
        challenge != NULL
            ? cJSON_GetObjectItemCaseSensitive(challenge, "server_nonce")
            : NULL;
    const cJSON *server_proof =
        challenge != NULL
            ? cJSON_GetObjectItemCaseSensitive(challenge, "server_proof")
            : NULL;

    bool fields_valid = cJSON_IsString(type) &&
                        strcmp(cJSON_GetStringValue(type),
                               TCP_AUTH_TYPE_CHALLENGE) == 0 &&
                        cJSON_IsString(echoed_client_nonce) &&
                        strcmp(cJSON_GetStringValue(echoed_client_nonce),
                               client_nonce) == 0 &&
                        cJSON_IsString(server_nonce) &&
                        strlen(cJSON_GetStringValue(server_nonce)) ==
                            COMM_AUTH_NONCE_HEX_LEN &&
                        cJSON_IsString(server_proof);

    char expected_server_proof[COMM_AUTH_PROOF_HEX_LEN + 1];
    char client_proof[COMM_AUTH_PROOF_HEX_LEN + 1];
    bool proof_valid = fields_valid &&
                       comm_auth_build_proof(
                           config->comm_psk,
                           "server",
                           client_nonce,
                           cJSON_GetStringValue(server_nonce),
                           expected_server_proof) &&
                       comm_auth_verify_proof(
                           expected_server_proof,
                           cJSON_GetStringValue(server_proof)) &&
                       comm_auth_build_proof(
                           config->comm_psk,
                           "client",
                           client_nonce,
                           cJSON_GetStringValue(server_nonce),
                           client_proof);
    cJSON_Delete(challenge);
    if (!proof_valid) {
        ESP_LOGW(TAG, "robot master authentication proof rejected");
        return false;
    }

    if (!send_auth_message(socket_fd,
                           TCP_AUTH_TYPE_RESPONSE,
                           "client_proof",
                           client_proof,
                           NULL,
                           NULL)) {
        return false;
    }

    frame_length = 0;
    if (!receive_line_until(socket_fd,
                            deadline,
                            frame,
                            sizeof(frame),
                            &frame_length)) {
        ESP_LOGW(TAG, "authentication confirmation timeout");
        return false;
    }
    cJSON *confirmation = parse_exact_object(frame, frame_length);
    type = confirmation != NULL
               ? cJSON_GetObjectItemCaseSensitive(confirmation, "type")
               : NULL;
    bool authenticated = cJSON_IsString(type) &&
                         strcmp(cJSON_GetStringValue(type),
                                TCP_AUTH_TYPE_OK) == 0;
    cJSON_Delete(confirmation);
    return authenticated;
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

static void endpoint_ip_to_string(const robot_tcp_endpoint_t *endpoint,
                                  char *buffer,
                                  size_t buffer_len)
{
    const char *ip = inet_ntoa(endpoint->address.sin_addr);
    snprintf(buffer, buffer_len, "%s", ip != NULL ? ip : "0.0.0.0");
}

static bool parse_discovery_reply(const char *payload,
                                  size_t payload_length,
                                  const struct sockaddr_in *sender,
                                  robot_tcp_endpoint_t *endpoint)
{
    char json[ROBOT_DISCOVERY_PACKET_MAX + 1];
    if (payload_length == 0 || payload_length > ROBOT_DISCOVERY_PACKET_MAX) {
        return false;
    }
    memcpy(json, payload, payload_length);
    json[payload_length] = '\0';

    cJSON *root = parse_exact_object(json, payload_length);
    if (root == NULL) {
        ESP_LOGW(TAG, "invalid UDP discovery reply ignored: %.*s",
                 (int)payload_length,
                 payload);
        return false;
    }

    const cJSON *type = cJSON_GetObjectItemCaseSensitive(root, "type");
    const cJSON *tcp_port =
        cJSON_GetObjectItemCaseSensitive(root, "tcp_port");

    bool valid = cJSON_GetArraySize(root) == 2 &&
                 cJSON_IsString(type) &&
                 strcmp(type->valuestring, ROBOT_DISCOVERY_REPLY_TYPE) == 0 &&
                 cJSON_IsNumber(tcp_port) &&
                 tcp_port->valueint > 0 &&
                 tcp_port->valueint <= UINT16_MAX;
    if (valid) {
        endpoint->address = *sender;
        endpoint->address.sin_family = AF_INET;
        endpoint->address.sin_port = htons((uint16_t)tcp_port->valueint);
    } else {
        ESP_LOGW(TAG, "unexpected UDP discovery reply ignored: %s", json);
    }

    cJSON_Delete(root);
    return valid;
}

static int create_discovery_socket(void)
{
    int socket_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (socket_fd < 0) {
        ESP_LOGW(TAG, "UDP discovery socket create failed: errno=%d", errno);
        return -1;
    }

    int enabled = 1;
    if (setsockopt(socket_fd,
                   SOL_SOCKET,
                   SO_BROADCAST,
                   &enabled,
                   sizeof(enabled)) != 0) {
        ESP_LOGW(TAG, "UDP broadcast option failed: errno=%d", errno);
        close(socket_fd);
        return -1;
    }

    int flags = fcntl(socket_fd, F_GETFL, 0);
    if (flags < 0 || fcntl(socket_fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        ESP_LOGW(TAG, "UDP discovery nonblocking setup failed: errno=%d", errno);
        close(socket_fd);
        return -1;
    }

    struct sockaddr_in local = {
        .sin_family = AF_INET,
        .sin_port = htons(0),
        .sin_addr = {
            .s_addr = htonl(INADDR_ANY),
        },
    };
    if (bind(socket_fd, (const struct sockaddr *)&local, sizeof(local)) != 0) {
        ESP_LOGW(TAG, "UDP discovery bind failed: errno=%d", errno);
        close(socket_fd);
        return -1;
    }

    return socket_fd;
}

static bool get_subnet_broadcast_address(uint32_t *address)
{
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t ip_info = {0};
    if (netif == NULL ||
        esp_netif_get_ip_info(netif, &ip_info) != ESP_OK ||
        ip_info.ip.addr == 0U ||
        ip_info.netmask.addr == 0U) {
        return false;
    }

    *address = (ip_info.ip.addr & ip_info.netmask.addr) |
               ~ip_info.netmask.addr;
    return true;
}

static bool sender_is_on_local_subnet(const struct sockaddr_in *sender)
{
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t ip_info = {0};
    if (sender == NULL || netif == NULL ||
        esp_netif_get_ip_info(netif, &ip_info) != ESP_OK ||
        ip_info.ip.addr == 0U || ip_info.netmask.addr == 0U) {
        return false;
    }

    return (sender->sin_addr.s_addr & ip_info.netmask.addr) ==
           (ip_info.ip.addr & ip_info.netmask.addr);
}

static bool send_discovery_packet(int socket_fd, uint32_t address)
{
    struct sockaddr_in broadcast = {
        .sin_family = AF_INET,
        .sin_port = htons(TCP_COMM_DISCOVERY_PORT),
        .sin_addr = {
            .s_addr = address,
        },
    };

    const size_t payload_length = strlen(ROBOT_DISCOVERY_PAYLOAD);
    ssize_t sent = sendto(socket_fd,
                          ROBOT_DISCOVERY_PAYLOAD,
                          payload_length,
                          0,
                          (const struct sockaddr *)&broadcast,
                          sizeof(broadcast));
    if (sent != (ssize_t)payload_length) {
        ESP_LOGW(TAG, "UDP discovery broadcast failed: errno=%d", errno);
        return false;
    }

    char ip[16];
    const char *address_text = inet_ntoa(broadcast.sin_addr);
    snprintf(ip, sizeof(ip), "%s", address_text != NULL ? address_text : "0.0.0.0");
    ESP_LOGI(TAG,
             "UDP discovery broadcast sent: %s -> %s:%u",
             ROBOT_DISCOVERY_PAYLOAD,
             ip,
             TCP_COMM_DISCOVERY_PORT);
    return true;
}

static bool send_discovery_broadcast(int socket_fd)
{
    bool sent = send_discovery_packet(socket_fd, htonl(INADDR_BROADCAST));

    uint32_t subnet_broadcast = 0;
    if (get_subnet_broadcast_address(&subnet_broadcast) &&
        subnet_broadcast != htonl(INADDR_BROADCAST)) {
        sent = send_discovery_packet(socket_fd, subnet_broadcast) || sent;
    }

    return sent;
}

static bool wait_for_discovery_reply(int socket_fd,
                                     robot_tcp_endpoint_t *endpoint)
{
    TickType_t deadline =
        xTaskGetTickCount() +
        pdMS_TO_TICKS(ROBOT_DISCOVERY_REPLY_TIMEOUT_MS);

    while (wifi_sta_is_connected()) {
        TickType_t now = xTaskGetTickCount();
        if ((int32_t)(deadline - now) <= 0) {
            return false;
        }

        uint32_t remaining_ms = (uint32_t)pdTICKS_TO_MS(deadline - now);
        int read_ready = wait_for_socket(socket_fd, true, remaining_ms);
        if (read_ready < 0) {
            ESP_LOGW(TAG, "UDP discovery wait failed: errno=%d", errno);
            return false;
        }
        if (read_ready == 0) {
            continue;
        }

        char reply[ROBOT_DISCOVERY_PACKET_MAX];
        struct sockaddr_in sender = {0};
        socklen_t sender_length = sizeof(sender);
        ssize_t received = recvfrom(socket_fd,
                                    reply,
                                    sizeof(reply),
                                    0,
                                    (struct sockaddr *)&sender,
                                    &sender_length);
        if (received < 0) {
            if (errno == EINTR || errno == EAGAIN ||
                errno == EWOULDBLOCK) {
                continue;
            }
            ESP_LOGW(TAG, "UDP discovery receive failed: errno=%d", errno);
            return false;
        }

        if (!sender_is_on_local_subnet(&sender)) {
            ESP_LOGW(TAG, "UDP discovery reply outside local subnet ignored");
            continue;
        }

        if (parse_discovery_reply(reply,
                                  (size_t)received,
                                  &sender,
                                  endpoint)) {
            char ip[16];
            endpoint_ip_to_string(endpoint, ip, sizeof(ip));
            ESP_LOGI(TAG,
                     "robot master discovered: %s:%u",
                     ip,
                     ntohs(endpoint->address.sin_port));
            return true;
        }
    }

    return false;
}

static void wait_before_next_discovery(uint32_t wait_ms)
{
    uint32_t waited_ms = 0;
    while (waited_ms < wait_ms && wifi_sta_is_connected()) {
        uint32_t delay_ms = wait_ms - waited_ms;
        if (delay_ms > 100U) {
            delay_ms = 100U;
        }
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
        waited_ms += delay_ms;
    }
}

static bool discover_robot_master(robot_tcp_endpoint_t *endpoint)
{
    int socket_fd = create_discovery_socket();
    if (socket_fd < 0) {
        wait_before_next_discovery(ROBOT_DISCOVERY_BACKOFF_INITIAL_MS);
        return false;
    }

    uint32_t backoff_ms = ROBOT_DISCOVERY_BACKOFF_INITIAL_MS;
    while (wifi_sta_is_connected()) {
        if (send_discovery_broadcast(socket_fd) &&
            wait_for_discovery_reply(socket_fd, endpoint)) {
            close(socket_fd);
            return true;
        }

        uint32_t jitter_ms =
            esp_random() % (ROBOT_DISCOVERY_JITTER_MAX_MS + 1U);
        ESP_LOGW(TAG,
                 "UDP discovery reply timeout; retrying in %lu ms",
                 (unsigned long)(backoff_ms + jitter_ms));
        wait_before_next_discovery(backoff_ms + jitter_ms);
        if (backoff_ms < ROBOT_DISCOVERY_BACKOFF_MAX_MS) {
            uint32_t doubled = backoff_ms * 2U;
            backoff_ms = doubled < ROBOT_DISCOVERY_BACKOFF_MAX_MS
                             ? doubled
                             : ROBOT_DISCOVERY_BACKOFF_MAX_MS;
        }
    }

    close(socket_fd);
    return false;
}

static int connect_to_server(const robot_tcp_endpoint_t *endpoint)
{
    int socket_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (socket_fd < 0) {
        ESP_LOGW(TAG, "TCP socket create failed: errno=%d", errno);
        return -1;
    }

    int flags = fcntl(socket_fd, F_GETFL, 0);
    if (flags < 0 || fcntl(socket_fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        ESP_LOGW(TAG, "TCP nonblocking setup failed: errno=%d", errno);
        close(socket_fd);
        return -1;
    }

    int result = connect(socket_fd,
                         (const struct sockaddr *)&endpoint->address,
                         sizeof(endpoint->address));
    if (result != 0 && errno != EINPROGRESS && errno != EWOULDBLOCK) {
        ESP_LOGW(TAG, "TCP connect start failed: errno=%d", errno);
        close(socket_fd);
        return -1;
    }

    if (result != 0) {
        if (wait_for_socket(socket_fd, false, TCP_CONNECT_TIMEOUT_MS) <= 0) {
            ESP_LOGW(TAG, "TCP connect timeout");
            close(socket_fd);
            return -1;
        }

        int socket_error = 0;
        socklen_t error_length = sizeof(socket_error);
        if (getsockopt(socket_fd,
                       SOL_SOCKET,
                       SO_ERROR,
                       &socket_error,
                       &error_length) != 0 ||
            socket_error != 0) {
            ESP_LOGW(TAG, "TCP connect failed: socket_error=%d errno=%d",
                     socket_error,
                     errno);
            close(socket_fd);
            return -1;
        }
    }

    if (!configure_connected_socket(socket_fd)) {
        close(socket_fd);
        return -1;
    }

    return socket_fd;
}

typedef enum {
    TCP_CONTROL_FRAME_NONE,
    TCP_CONTROL_FRAME_HEARTBEAT,
    TCP_CONTROL_FRAME_ALIVE,
} tcp_control_frame_t;

static tcp_control_frame_t parse_control_frame(const char *data,
                                               size_t length)
{
    const char *parse_end = NULL;
    cJSON *root = cJSON_ParseWithLengthOpts(data,
                                            length,
                                            &parse_end,
                                            false);
    if (root == NULL || !cJSON_IsObject(root)) {
        cJSON_Delete(root);
        return TCP_CONTROL_FRAME_NONE;
    }

    while (parse_end != NULL &&
           parse_end < data + length &&
           (*parse_end == ' ' || *parse_end == '\t' ||
            *parse_end == '\r' || *parse_end == '\n')) {
        parse_end++;
    }
    if (parse_end != data + length) {
        cJSON_Delete(root);
        return TCP_CONTROL_FRAME_NONE;
    }

    const cJSON *type = cJSON_GetObjectItemCaseSensitive(root, "type");
    tcp_control_frame_t frame = TCP_CONTROL_FRAME_NONE;
    if (cJSON_IsString(type)) {
        const char *value = cJSON_GetStringValue(type);
        if (strcmp(value, TCP_CONTROL_TYPE_ALIVE) == 0) {
            frame = TCP_CONTROL_FRAME_ALIVE;
        } else if (strcmp(value, TCP_CONTROL_TYPE_HEARTBEAT) == 0) {
            frame = TCP_CONTROL_FRAME_HEARTBEAT;
        }
    }

    cJSON_Delete(root);
    return frame;
}

static bool handle_complete_command_line(int socket_fd,
                                         uint32_t generation,
                                         tcp_rx_state_t *state,
                                         bool *alive_received)
{
    while (state->length > 0 &&
           state->data[state->length - 1U] == '\r') {
        state->length--;
    }

    if (state->discarding) {
        ESP_LOGW(TAG, "oversized or invalid TCP command frame rejected");
        tcp_comm_publish_command_state("", "fault");
    } else if (state->length > 0 && s_command_callback != NULL) {
        state->data[state->length] = '\0';
        tcp_control_frame_t control =
            parse_control_frame(state->data, state->length);
        if (control == TCP_CONTROL_FRAME_ALIVE) {
            if (alive_received != NULL) {
                *alive_received = true;
            }
        } else if (control == TCP_CONTROL_FRAME_HEARTBEAT) {
            if (!send_control_message(socket_fd,
                                      TCP_CONTROL_TYPE_ALIVE)) {
                return false;
            }
        } else {
            s_command_callback(state->data, state->length);
        }
    }

    state->length = 0;
    state->discarding = false;
    return flush_tx_queue(socket_fd, generation);
}

static bool process_received_bytes(int socket_fd,
                                   uint32_t generation,
                                   tcp_rx_state_t *state,
                                   const char *data,
                                   size_t length,
                                   bool *alive_received)
{
    for (size_t i = 0; i < length; ++i) {
        unsigned char byte = (unsigned char)data[i];
        if (byte == '\n') {
            if (!handle_complete_command_line(socket_fd,
                                              generation,
                                              state,
                                              alive_received)) {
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
            set_state(TCP_COMM_STATE_WAIT_WIFI);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (!app_config_comm_auth_ready()) {
            set_state(TCP_COMM_STATE_AUTH_REQUIRED);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        set_state(TCP_COMM_STATE_DISCOVERING);
        robot_tcp_endpoint_t endpoint = {0};
        if (!discover_robot_master(&endpoint)) {
            set_state(wifi_sta_is_connected()
                          ? TCP_COMM_STATE_RECONNECT_BACKOFF
                          : TCP_COMM_STATE_WAIT_WIFI);
            wait_before_reconnect(config->tcp_reconnect_ms);
            continue;
        }

        set_state(TCP_COMM_STATE_CONNECTING);
        int socket_fd = connect_to_server(&endpoint);
        if (socket_fd < 0) {
            char ip[16];
            endpoint_ip_to_string(&endpoint, ip, sizeof(ip));
            ESP_LOGW(TAG,
                     "TCP connect failed: server=%s:%u; rediscovering",
                     ip,
                     ntohs(endpoint.address.sin_port));
            set_state(TCP_COMM_STATE_RECONNECT_BACKOFF);
            wait_before_reconnect(config->tcp_reconnect_ms);
            continue;
        }

        set_state(TCP_COMM_STATE_AUTHENTICATING);
        if (!authenticate_robot_master(socket_fd)) {
            ESP_LOGW(TAG,
                     "robot master authentication failed; rediscovering");
            shutdown(socket_fd, SHUT_RDWR);
            close(socket_fd);
            set_state(TCP_COMM_STATE_RECONNECT_BACKOFF);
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
            set_state(TCP_COMM_STATE_RECONNECT_BACKOFF);
            wait_before_reconnect(config->tcp_reconnect_ms);
            continue;
        }

        atomic_store(&s_connected, true);
        set_state(TCP_COMM_STATE_ONLINE);
        atomic_store(&s_force_status_publish, true);
        tcp_comm_publish_status_now();
        char ip[16];
        endpoint_ip_to_string(&endpoint, ip, sizeof(ip));
        ESP_LOGI(TAG,
                 "authenticated robot TCP channel ready: server=%s:%lu",
                 ip,
                 (unsigned long)ntohs(endpoint.address.sin_port));

        tcp_rx_state_t rx_state = {0};
        bool connection_healthy = flush_tx_queue(socket_fd, generation);
        TickType_t last_heartbeat_sent = xTaskGetTickCount();
        TickType_t alive_deadline = 0;
        bool alive_pending = false;
        while (connection_healthy && wifi_sta_is_connected() &&
               !atomic_load(&s_disconnect_requested)) {
            if (!flush_tx_queue(socket_fd, generation)) {
                connection_healthy = false;
                break;
            }

            TickType_t now = xTaskGetTickCount();
            if (alive_pending &&
                (int32_t)(now - alive_deadline) >= 0) {
                ESP_LOGW(TAG,
                         "TCP alive timeout; reconnecting");
                connection_healthy = false;
                break;
            }
            if (!alive_pending &&
                (now - last_heartbeat_sent) >=
                    pdMS_TO_TICKS(TCP_HEARTBEAT_INTERVAL_MS)) {
                if (!send_control_message(socket_fd,
                                          TCP_CONTROL_TYPE_HEARTBEAT)) {
                    ESP_LOGW(TAG, "TCP heartbeat send failed");
                    connection_healthy = false;
                    break;
                }
                last_heartbeat_sent = now;
                alive_deadline =
                    now + pdMS_TO_TICKS(TCP_ALIVE_TIMEOUT_MS);
                alive_pending = true;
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

            bool alive_received = false;
            connection_healthy = process_received_bytes(
                socket_fd,
                generation,
                &rx_state,
                received,
                (size_t)received_length,
                &alive_received);
            if (alive_received) {
                alive_pending = false;
            }
        }

        atomic_store(&s_connected, false);
        shutdown(socket_fd, SHUT_RDWR);
        close(socket_fd);
        xQueueReset(s_tx_queue);
        atomic_store(&s_force_status_publish, true);
        ESP_LOGW(TAG, "robot TCP channel disconnected; automatic reconnect enabled");
        set_state(wifi_sta_is_connected()
                      ? TCP_COMM_STATE_RECONNECT_BACKOFF
                      : TCP_COMM_STATE_WAIT_WIFI);
        wait_before_reconnect(config->tcp_reconnect_ms);
    }
}

void tcp_comm_start(tcp_command_callback_t command_callback)
{
    s_command_callback = command_callback;

    if (s_started) {
        return;
    }

    set_state(TCP_COMM_STATE_WAIT_WIFI);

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
             "TCP client started: discovery_port=%u, authentication=%s",
             TCP_COMM_DISCOVERY_PORT,
             app_config_comm_auth_ready() ? "configured" : "required");
}
