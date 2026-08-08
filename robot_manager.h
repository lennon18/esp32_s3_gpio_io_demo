#pragma once

#include "json_protocol.h"
#include "tcp_server.h"
#include "udp_server.h"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>

namespace robot_control {

struct RobotManagerConfig {
    std::uint16_t udpPort = 5000;
    std::uint16_t tcpPort = 8888;
};

class RobotManager {
public:
    explicit RobotManager(RobotManagerConfig config = {});
    ~RobotManager();

    RobotManager(const RobotManager &) = delete;
    RobotManager &operator=(const RobotManager &) = delete;

    bool start();
    void stop();

    bool openLeft();
    bool closeLeft();
    bool openRight();
    bool closeRight();
    bool stopDoor();
    bool queryStatus();
    bool sendCommand(const std::string &command);

    bool isConnected() const;
    IncomingMessage lastMessage() const;
    void printClients() const;
    void printHelp() const;

private:
    void handleTcpMessage(std::uint64_t clientId, const std::string &line);
    void handleClientConnected(std::uint64_t clientId,
                               const std::string &endpoint);
    void handleClientDisconnected(std::uint64_t clientId,
                                  const std::string &endpoint);
    void updateLastMessage(const IncomingMessage &message);
    std::string nextCmdId();
    void log(const std::string &message) const;

    RobotManagerConfig config_;
    UdpServer udpServer_;
    TcpServer tcpServer_;

    mutable std::mutex mutex_;
    IncomingMessage lastMessage_;
    std::string commandSessionPrefix_;
    std::uint64_t commandSequence_ = 1;
    std::atomic_bool running_{false};
};

}  // namespace robot_control
