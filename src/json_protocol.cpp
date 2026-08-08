#include "json_protocol.h"

#include <stdio.h>
#include <string.h>

extern "C" {
#include "cJSON.h"
}

namespace {

void setError(char *error, size_t errorSize, const char *message)
{
    if (error != nullptr && errorSize > 0) {
        snprintf(error, errorSize, "%s", message != nullptr ? message : "");
    }
}

void copyString(char *destination, size_t destinationSize, const char *source)
{
    if (destination == nullptr || destinationSize == 0) {
        return;
    }
    snprintf(destination, destinationSize, "%s", source != nullptr ? source : "");
}

bool validCmdId(const char *cmdId)
{
    if (cmdId == nullptr) {
        return false;
    }

    size_t length = strlen(cmdId);
    if (length == 0 || length > ROBOT_CMD_ID_MAX_LEN) {
        return false;
    }

    for (size_t i = 0; i < length; ++i) {
        char c = cmdId[i];
        bool allowed = (c >= 'a' && c <= 'z') ||
                       (c >= 'A' && c <= 'Z') ||
                       (c >= '0' && c <= '9') ||
                       c == '-' ||
                       c == '_' ||
                       c == '.';
        if (!allowed) {
            return false;
        }
    }
    return true;
}

bool printJson(cJSON *root, char *output, size_t outputSize)
{
    if (root == nullptr || output == nullptr || outputSize == 0) {
        cJSON_Delete(root);
        return false;
    }

    bool ok = cJSON_PrintPreallocated(root,
                                      output,
                                      static_cast<int>(outputSize),
                                      false) != 0;
    cJSON_Delete(root);
    return ok;
}

bool addString(cJSON *root, const char *name, const char *value)
{
    return cJSON_AddStringToObject(root, name, value != nullptr ? value : "") != nullptr;
}

bool addNumber(cJSON *root, const char *name, double value)
{
    return cJSON_AddNumberToObject(root, name, value) != nullptr;
}

}  // namespace

namespace JsonProtocol {

const char *commandName(RobotCommandType command)
{
    switch (command) {
    case ROBOT_COMMAND_OPEN_LEFT:
        return "open_left";
    case ROBOT_COMMAND_OPEN_RIGHT:
        return "open_right";
    case ROBOT_COMMAND_CLOSE_LEFT:
        return "close_left";
    case ROBOT_COMMAND_CLOSE_RIGHT:
        return "close_right";
    case ROBOT_COMMAND_STOP:
        return "stop";
    case ROBOT_COMMAND_QUERY_STATUS:
        return "query_status";
    case ROBOT_COMMAND_INVALID:
    default:
        return "invalid";
    }
}

RobotCommandType commandFromName(const char *name)
{
    if (name == nullptr) {
        return ROBOT_COMMAND_INVALID;
    }
    if (strcmp(name, "open_left") == 0) {
        return ROBOT_COMMAND_OPEN_LEFT;
    }
    if (strcmp(name, "open_right") == 0) {
        return ROBOT_COMMAND_OPEN_RIGHT;
    }
    if (strcmp(name, "close_left") == 0) {
        return ROBOT_COMMAND_CLOSE_LEFT;
    }
    if (strcmp(name, "close_right") == 0) {
        return ROBOT_COMMAND_CLOSE_RIGHT;
    }
    if (strcmp(name, "stop") == 0) {
        return ROBOT_COMMAND_STOP;
    }
    if (strcmp(name, "query_status") == 0) {
        return ROBOT_COMMAND_QUERY_STATUS;
    }
    return ROBOT_COMMAND_INVALID;
}

bool parseCommand(const char *data,
                  size_t length,
                  RobotCommandMessage &message,
                  char *error,
                  size_t errorSize)
{
    memset(&message, 0, sizeof(message));
    message.command = ROBOT_COMMAND_INVALID;

    if (data == nullptr || length == 0) {
        setError(error, errorSize, "empty payload");
        return false;
    }

    cJSON *root = cJSON_ParseWithLength(data, length);
    if (root == nullptr || !cJSON_IsObject(root)) {
        cJSON_Delete(root);
        setError(error, errorSize, "payload is not a JSON object");
        return false;
    }

    cJSON *cmdIdItem = cJSON_GetObjectItemCaseSensitive(root, "cmd_id");
    cJSON *commandItem = cJSON_GetObjectItemCaseSensitive(root, "command");
    if (!cJSON_IsString(cmdIdItem) || !validCmdId(cmdIdItem->valuestring)) {
        cJSON_Delete(root);
        setError(error, errorSize, "invalid cmd_id");
        return false;
    }
    if (!cJSON_IsString(commandItem)) {
        cJSON_Delete(root);
        setError(error, errorSize, "missing command");
        return false;
    }

    copyString(message.cmdId, sizeof(message.cmdId), cmdIdItem->valuestring);

    RobotCommandType command = commandFromName(commandItem->valuestring);
    if (command == ROBOT_COMMAND_INVALID) {
        cJSON_Delete(root);
        setError(error, errorSize, "unsupported command");
        return false;
    }

    message.command = command;
    cJSON_Delete(root);
    setError(error, errorSize, "");
    return true;
}

bool parseDiscoveryReply(const char *data,
                         size_t length,
                         const IPAddress &senderIp,
                         RobotTcpEndpoint &endpoint,
                         char *error,
                         size_t errorSize)
{
    memset(&endpoint, 0, sizeof(endpoint));
    endpoint.ip = senderIp;

    if (data == nullptr || length == 0) {
        setError(error, errorSize, "empty discovery reply");
        return false;
    }

    cJSON *root = cJSON_ParseWithLength(data, length);
    if (root == nullptr || !cJSON_IsObject(root)) {
        cJSON_Delete(root);
        setError(error, errorSize, "discovery reply is not JSON");
        return false;
    }

    cJSON *typeItem = cJSON_GetObjectItemCaseSensitive(root, "type");
    if (typeItem != nullptr &&
        (!cJSON_IsString(typeItem) ||
         (strcmp(typeItem->valuestring, "robot_tcp_info") != 0 &&
          strcmp(typeItem->valuestring, "robot_discovery_reply") != 0))) {
        cJSON_Delete(root);
        setError(error, errorSize, "unexpected discovery reply type");
        return false;
    }

    cJSON *portItem = cJSON_GetObjectItemCaseSensitive(root, "port");
    if (portItem == nullptr) {
        portItem = cJSON_GetObjectItemCaseSensitive(root, "tcp_port");
    }
    if (!cJSON_IsNumber(portItem) ||
        portItem->valuedouble < 1.0 ||
        portItem->valuedouble > 65535.0) {
        cJSON_Delete(root);
        setError(error, errorSize, "invalid TCP port");
        return false;
    }

    cJSON *ipItem = cJSON_GetObjectItemCaseSensitive(root, "ip");
    if (cJSON_IsString(ipItem) && ipItem->valuestring[0] != '\0') {
        IPAddress parsedIp;
        if (!parsedIp.fromString(ipItem->valuestring)) {
            cJSON_Delete(root);
            setError(error, errorSize, "invalid TCP IP");
            return false;
        }
        endpoint.ip = parsedIp;
    }

    endpoint.port = static_cast<uint16_t>(portItem->valueint);

    cJSON *nameItem = cJSON_GetObjectItemCaseSensitive(root, "name");
    if (cJSON_IsString(nameItem)) {
        copyString(endpoint.name, sizeof(endpoint.name), nameItem->valuestring);
    }

    cJSON_Delete(root);
    setError(error, errorSize, "");
    return true;
}

bool isHeartbeatAck(const char *data, size_t length)
{
    if (data == nullptr || length == 0) {
        return false;
    }

    cJSON *root = cJSON_ParseWithLength(data, length);
    if (root == nullptr || !cJSON_IsObject(root)) {
        cJSON_Delete(root);
        return false;
    }

    cJSON *typeItem = cJSON_GetObjectItemCaseSensitive(root, "type");
    bool ack = cJSON_IsString(typeItem) &&
               strcmp(typeItem->valuestring, "heartbeat_ack") == 0;
    cJSON_Delete(root);
    return ack;
}

bool buildReply(const char *cmdId,
                const char *state,
                char *output,
                size_t outputSize)
{
    cJSON *root = cJSON_CreateObject();
    if (root == nullptr) {
        return false;
    }
    if (!addString(root, "cmd_id", cmdId) ||
        !addString(root, "state", state != nullptr ? state : "unknown")) {
        cJSON_Delete(root);
        return false;
    }
    return printJson(root, output, outputSize);
}

bool buildStatus(const char *cmdId,
                 const RobotStatusSnapshot &status,
                 char *output,
                 size_t outputSize)
{
    cJSON *root = cJSON_CreateObject();
    if (root == nullptr) {
        return false;
    }
    if (cmdId != nullptr && cmdId[0] != '\0') {
        if (!addString(root, "cmd_id", cmdId)) {
            cJSON_Delete(root);
            return false;
        }
    }
    if (!addString(root, "state", status.state != nullptr ? status.state : "unknown") ||
        !addString(root, "motor", status.motor != nullptr ? status.motor : "unknown") ||
        !addNumber(root, "fault", static_cast<double>(status.fault))) {
        cJSON_Delete(root);
        return false;
    }
    return printJson(root, output, outputSize);
}

bool buildHeartbeat(uint32_t uptimeMs,
                    char *output,
                    size_t outputSize)
{
    cJSON *root = cJSON_CreateObject();
    if (root == nullptr) {
        return false;
    }
    if (!addString(root, "type", "heartbeat") ||
        !addNumber(root, "uptime_ms", static_cast<double>(uptimeMs))) {
        cJSON_Delete(root);
        return false;
    }
    return printJson(root, output, outputSize);
}

}  // namespace JsonProtocol
