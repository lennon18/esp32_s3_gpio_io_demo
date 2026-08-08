#pragma once

#include <Arduino.h>
#include <IPAddress.h>

#define ROBOT_CMD_ID_MAX_LEN 32
#define ROBOT_STATE_MAX_LEN 32
#define ROBOT_DISCOVERY_NAME_MAX_LEN 32

enum RobotCommandType {
    ROBOT_COMMAND_INVALID = 0,
    ROBOT_COMMAND_OPEN_LEFT,
    ROBOT_COMMAND_OPEN_RIGHT,
    ROBOT_COMMAND_CLOSE_LEFT,
    ROBOT_COMMAND_CLOSE_RIGHT,
    ROBOT_COMMAND_STOP,
    ROBOT_COMMAND_QUERY_STATUS,
};

struct RobotCommandMessage {
    char cmdId[ROBOT_CMD_ID_MAX_LEN + 1];
    RobotCommandType command;
};

struct RobotTcpEndpoint {
    IPAddress ip;
    uint16_t port;
    char name[ROBOT_DISCOVERY_NAME_MAX_LEN + 1];
};

struct RobotStatusSnapshot {
    const char *state;
    const char *motor;
    uint32_t fault;
};

namespace JsonProtocol {

const char *commandName(RobotCommandType command);
RobotCommandType commandFromName(const char *name);

bool parseCommand(const char *data,
                  size_t length,
                  RobotCommandMessage &message,
                  char *error,
                  size_t errorSize);

bool parseDiscoveryReply(const char *data,
                         size_t length,
                         const IPAddress &senderIp,
                         RobotTcpEndpoint &endpoint,
                         char *error,
                         size_t errorSize);

bool isHeartbeatAck(const char *data, size_t length);

bool buildReply(const char *cmdId,
                const char *state,
                char *output,
                size_t outputSize);

bool buildStatus(const char *cmdId,
                 const RobotStatusSnapshot &status,
                 char *output,
                 size_t outputSize);

bool buildHeartbeat(uint32_t uptimeMs,
                    char *output,
                    size_t outputSize);

}  // namespace JsonProtocol
