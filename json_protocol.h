#pragma once

#include <cstdint>
#include <string>

namespace robot_control {

enum class IncomingType {
    Unknown,
    State,
    Status,
    Fault,
    Heartbeat,
    HeartbeatAck,
};

struct IncomingMessage {
    IncomingType type = IncomingType::Unknown;
    std::string cmdId;
    std::string state;
    std::string motor;
    std::string deviceId;
    std::uint32_t fault = 0;
    std::string rawType;
    std::string rawJson;
};

class JsonProtocol {
public:
    static std::string buildDiscoveryReply(std::uint16_t tcpPort);
    static std::string buildCommand(const std::string &cmdId,
                                    const std::string &command);
    static std::string buildHeartbeatAck();
    static bool parseIncoming(const std::string &json,
                              IncomingMessage &message,
                              std::string &error);

private:
    static std::string escape(const std::string &value);
};

}  // namespace robot_control
