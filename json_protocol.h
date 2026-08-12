#pragma once

#include <cstdint>
#include <string>

namespace robot_control {

enum class IncomingType {
    Unknown,
    Online,
    Command,
    State,
    Status,
    Fault,
    Heartbeat,
    Alive,
    AuthHello,
    AuthChallenge,
    AuthResponse,
    AuthOk,
};

struct IncomingMessage {
    IncomingType type = IncomingType::Unknown;
    std::string cmdId;
    std::string command;
    std::string state;
    std::string left;
    std::string right;
    std::string motor;
    std::string clientNonce;
    std::string serverNonce;
    std::string clientProof;
    std::string serverProof;
    std::string faults = "[]";
    bool online = false;
    bool hasOnline = false;
    bool rightEnabled = false;
    bool hasRightEnabled = false;
    std::string rawType;
    std::string rawJson;
};

class JsonProtocol {
public:
    static std::string buildDiscoveryReply(std::uint16_t tcpPort);
    static std::string buildCommand(const std::string &cmdId,
                                    const std::string &command);
    static std::string buildAlive();
    static std::string buildAuthChallenge(const std::string &clientNonce,
                                          const std::string &serverNonce,
                                          const std::string &serverProof);
    static std::string buildAuthOk();
    static bool parseIncoming(const std::string &json,
                              IncomingMessage &message,
                              std::string &error);

private:
    static std::string escape(const std::string &value);
};

}  // namespace robot_control
