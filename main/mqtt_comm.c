#include "mqtt_comm.h"

#include <stdint.h>
#include <stdio.h>
#include <stdatomic.h>
#include <string.h>

#include "app_config.h"
#include "cJSON.h"
#include "door_status.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mqtt_client.h"

static const char *TAG = "mqtt_comm";

#define MQTT_TOPIC_MAX_LEN 128
#define MQTT_COMMAND_MAX_PAYLOAD 256
#define MQTT_STATUS_TASK_STACK 4096
#define MQTT_STATUS_TASK_PRIORITY 5
#define MQTT_STATUS_POLL_MS 100

static esp_mqtt_client_handle_t s_client;
static mqtt_command_callback_t s_command_callback;
static atomic_bool s_connected = ATOMIC_VAR_INIT(false);
static atomic_bool s_force_status_publish = ATOMIC_VAR_INIT(false);

static char s_command_topic[MQTT_TOPIC_MAX_LEN];
static char s_reply_topic[MQTT_TOPIC_MAX_LEN];
static char s_status_topic[MQTT_TOPIC_MAX_LEN];
static char s_fault_topic[MQTT_TOPIC_MAX_LEN];
static char s_online_topic[MQTT_TOPIC_MAX_LEN];

static void make_topic(char *destination,
                       size_t destination_size,
                       const char *device_id,
                       const char *suffix)
{
    snprintf(destination,
             destination_size,
             "cabinet/%s/%s",
             device_id,
             suffix);
}

static bool topic_equals(const char *topic,
                         int topic_length,
                         const char *expected)
{
    size_t expected_length = strlen(expected);
    return topic != NULL &&
           topic_length == (int)expected_length &&
           memcmp(topic, expected, expected_length) == 0;
}

static int publish_payload(const char *topic,
                           const char *payload,
                           int qos,
                           bool retain)
{
    if (!atomic_load(&s_connected) || s_client == NULL) {
        return -1;
    }

    int message_id = esp_mqtt_client_publish(s_client,
                                             topic,
                                             payload,
                                             0,
                                             qos,
                                             retain ? 1 : 0);
    if (message_id < 0) {
        ESP_LOGW(TAG, "publish failed: topic=%s", topic);
    }
    return message_id;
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

static char *create_status_json(const door_status_snapshot_t *status)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }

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

    char *payload = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return payload;
}

static char *create_fault_json(const door_status_snapshot_t *status)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }

    cJSON_AddStringToObject(root,
                            "left",
                            door_position_name(status->left));
    cJSON_AddStringToObject(root,
                            "right",
                            door_position_name(status->right));
    add_fault_array(root, status->faults);

    char *payload = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return payload;
}

static void publish_status_snapshot(const door_status_snapshot_t *status)
{
    char *payload = create_status_json(status);
    if (payload == NULL) {
        ESP_LOGE(TAG, "status JSON allocation failed");
        return;
    }

    publish_payload(s_status_topic, payload, 1, false);
    cJSON_free(payload);
}

static void publish_fault_snapshot(const door_status_snapshot_t *status)
{
    char *payload = create_fault_json(status);
    if (payload == NULL) {
        ESP_LOGE(TAG, "fault JSON allocation failed");
        return;
    }

    publish_payload(s_fault_topic, payload, 1, false);
    cJSON_free(payload);
}

void mqtt_comm_publish_reply(const char *cmd_id,
                             const char *stage,
                             const char *code)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return;
    }

    cJSON_AddStringToObject(root, "cmd_id", cmd_id != NULL ? cmd_id : "");
    cJSON_AddStringToObject(root, "stage", stage != NULL ? stage : "failed");
    cJSON_AddStringToObject(root, "code", code != NULL ? code : "INTERNAL_ERROR");

    char *payload = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);

    if (payload != NULL) {
        publish_payload(s_reply_topic, payload, 1, false);
        cJSON_free(payload);
    }
}

void mqtt_comm_publish_status_now(void)
{
    if (!atomic_load(&s_connected)) {
        atomic_store(&s_force_status_publish, true);
        return;
    }

    door_status_snapshot_t status;
    door_status_get(&status);
    publish_status_snapshot(&status);
    atomic_store(&s_force_status_publish, false);
}

bool mqtt_comm_is_connected(void)
{
    return atomic_load(&s_connected);
}

static void status_report_task(void *arg)
{
    (void)arg;
    const app_config_t *config = app_config_get();

    uint32_t last_revision = 0;
    uint32_t last_faults = UINT32_MAX;
    TickType_t last_periodic_publish = 0;

    while (1) {
        if (atomic_load(&s_connected)) {
            door_status_snapshot_t status;
            door_status_get(&status);
            TickType_t now = xTaskGetTickCount();

            bool changed = status.revision != last_revision;
            bool periodic =
                (now - last_periodic_publish) >=
                pdMS_TO_TICKS(config->mqtt_status_interval_ms);

            if (atomic_load(&s_force_status_publish) ||
                changed ||
                periodic) {
                publish_status_snapshot(&status);
                last_revision = status.revision;
                last_periodic_publish = now;
                atomic_store(&s_force_status_publish, false);
            }

            if (status.faults != last_faults) {
                publish_fault_snapshot(&status);
                last_faults = status.faults;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(MQTT_STATUS_POLL_MS));
    }
}

static void handle_connected(esp_mqtt_client_handle_t client)
{
    atomic_store(&s_connected, true);

    int message_id =
        esp_mqtt_client_subscribe(client, s_command_topic, 1);
    ESP_LOGI(TAG,
             "connected; subscribe %s QoS1, msg_id=%d",
             s_command_topic,
             message_id);

    publish_payload(s_online_topic,
                    "{\"online\":true}",
                    1,
                    true);
    atomic_store(&s_force_status_publish, true);
}

static void handle_command_data(const esp_mqtt_event_handle_t event)
{
    if (!topic_equals(event->topic,
                      event->topic_len,
                      s_command_topic)) {
        return;
    }

    if (event->total_data_len <= 0 ||
        event->total_data_len > MQTT_COMMAND_MAX_PAYLOAD ||
        event->current_data_offset != 0 ||
        event->data_len != event->total_data_len) {
        ESP_LOGW(TAG,
                 "command payload rejected: fragmented or length=%d",
                 event->total_data_len);
        return;
    }

    if (s_command_callback != NULL) {
        s_command_callback(event->data,
                           (size_t)event->data_len,
                           event->retain,
                           event->qos);
    }
}

static void mqtt_event_handler(void *handler_args,
                               esp_event_base_t base,
                               int32_t event_id,
                               void *event_data)
{
    (void)handler_args;
    (void)base;
    esp_mqtt_event_handle_t event =
        (esp_mqtt_event_handle_t)event_data;

    switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED:
        handle_connected(event->client);
        break;
    case MQTT_EVENT_DISCONNECTED:
        atomic_store(&s_connected, false);
        ESP_LOGW(TAG, "disconnected; automatic reconnect enabled");
        break;
    case MQTT_EVENT_DATA:
        handle_command_data(event);
        break;
    case MQTT_EVENT_ERROR:
        if (event->error_handle != NULL) {
            ESP_LOGE(TAG,
                     "MQTT error type=%d, esp_err=0x%x, socket_errno=%d",
                     event->error_handle->error_type,
                     event->error_handle->esp_tls_last_esp_err,
                     event->error_handle->esp_transport_sock_errno);
        }
        break;
    default:
        break;
    }
}

void mqtt_comm_start(mqtt_command_callback_t command_callback)
{
    const app_config_t *config = app_config_get();
    s_command_callback = command_callback;

    if (config->mqtt_broker_uri[0] == '\0') {
        ESP_LOGW(TAG, "MQTT broker URI is empty; MQTT disabled");
        return;
    }

    make_topic(s_command_topic,
               sizeof(s_command_topic),
               config->device_id,
               "command");
    make_topic(s_reply_topic,
               sizeof(s_reply_topic),
               config->device_id,
               "reply");
    make_topic(s_status_topic,
               sizeof(s_status_topic),
               config->device_id,
               "status");
    make_topic(s_fault_topic,
               sizeof(s_fault_topic),
               config->device_id,
               "fault");
    make_topic(s_online_topic,
               sizeof(s_online_topic),
               config->device_id,
               "online");

    esp_mqtt_client_config_t mqtt_config = {
        .broker.address.uri = config->mqtt_broker_uri,
        .credentials.client_id = config->device_id,
        .credentials.username =
            config->mqtt_username[0] != '\0'
                ? config->mqtt_username
                : NULL,
        .credentials.authentication.password =
            config->mqtt_password[0] != '\0'
                ? config->mqtt_password
                : NULL,
        .session.protocol_ver = MQTT_PROTOCOL_V_3_1_1,
        .session.keepalive = 30,
        .session.last_will.topic = s_online_topic,
        .session.last_will.msg = "{\"online\":false}",
        .session.last_will.msg_len = 0,
        .session.last_will.qos = 1,
        .session.last_will.retain = 1,
        .network.reconnect_timeout_ms =
            (int)config->mqtt_reconnect_ms,
        .network.disable_auto_reconnect = false,
        .task.stack_size = 6144,
        .buffer.size = 1024,
        .buffer.out_size = 1024,
    };

    s_client = esp_mqtt_client_init(&mqtt_config);
    ESP_ERROR_CHECK(s_client == NULL ? ESP_ERR_NO_MEM : ESP_OK);
    ESP_ERROR_CHECK(
        esp_mqtt_client_register_event(s_client,
                                       ESP_EVENT_ANY_ID,
                                       mqtt_event_handler,
                                       NULL));
    ESP_ERROR_CHECK(esp_mqtt_client_start(s_client));

    BaseType_t created = xTaskCreate(status_report_task,
                                     "mqtt_status",
                                     MQTT_STATUS_TASK_STACK,
                                     NULL,
                                     MQTT_STATUS_TASK_PRIORITY,
                                     NULL);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    ESP_LOGI(TAG,
             "client started: broker=%s, device_id=%s",
             config->mqtt_broker_uri,
             config->device_id);
}
