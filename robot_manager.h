#pragma once

#include "json_protocol.h"
#include "tcp_server.h"
#include "udp_server.h"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <condition_variable>
#include <cstdint>
#include <fstream>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace robot_control {

struct RobotManagerConfig {
    std::uint16_t udpPort = 5000;
    std::uint16_t tcpPort = 8888;
    std::chrono::milliseconds acknowledgementTimeout{2000};
    std::chrono::milliseconds resultRetryInterval{5000};
    std::chrono::milliseconds commandTimeout{10000};
    std::chrono::milliseconds motionTimeout{70000};
    std::chrono::milliseconds authenticationTimeout{5000};
    unsigned int maximumSendAttempts = 3;
    std::size_t maximumPendingCommands = 16;
    std::string preSharedKeyHex;
    std::string logFilePath = "Robot_Control.log";
    std::uintmax_t maximumLogBytes = 5U * 1024U * 1024U;
    unsigned int retainedLogFiles = 3;
};

enum class CommandOutcome {
    Completed,
    Failed,
    TimedOut,
    NotConnected,
    InvalidCommand,
    ManagerStopped,
};

struct CommandResult {
    std::string cmdId;
    std::string command;
    std::string state;
    CommandOutcome outcome = CommandOutcome::Failed;

    bool succeeded() const { return outcome == CommandOutcome::Completed; }
};

struct ConnectionSnapshot {
    std::uint64_t clientId = 0;
    std::string endpoint;
    bool socketConnected = false;
    bool authenticated = false;
    bool motionUncertain = true;
    IncomingMessage lastMessage;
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
    bool openAll();
    bool closeAll();
    bool stopDoor();
    bool queryStatus();
    bool resetFaults();
    bool sendCommand(const std::string &command);
    std::future<CommandResult> sendCommandAsync(const std::string &command);

    bool isConnected() const;
    IncomingMessage lastMessage() const;
    ConnectionSnapshot connection() const;
    void printClients() const;
    void printPending() const;
    void printHelp() const;

private:
    struct PendingCommand {
        std::uint64_t clientId = 0;
        std::string command;
        std::string json;
        std::chrono::steady_clock::time_point firstSent{};
        std::chrono::steady_clock::time_point lastSent{};
        std::chrono::steady_clock::time_point deadline{};
        unsigned int sendAttempts = 0;
        bool accepted = false;
        bool needsReplay = false;
        std::shared_ptr<std::promise<CommandResult>> promise;
    };

    struct AuthenticationSession {
        std::string endpoint;
        std::string clientNonce;
        std::string serverNonce;
        std::chrono::steady_clock::time_point deadline{};
        bool challengeSent = false;
    };

    bool enqueueCommand(
        const std::string &command,
        const std::shared_ptr<std::promise<CommandResult>> &promise);
    void monitorPendingCommands();
    void handleTcpMessage(std::uint64_t clientId, const std::string &line);
    void handleClientConnected(std::uint64_t clientId,
                               const std::string &endpoint);
    void handleClientDisconnected(std::uint64_t clientId,
                                  const std::string &endpoint);
    void handleAuthHello(std::uint64_t clientId,
                         const IncomingMessage &message);
    void handleAuthResponse(std::uint64_t clientId,
                            const IncomingMessage &message);
    void handleAuthenticatedMessage(std::uint64_t clientId,
                                    const IncomingMessage &message);
    void handleCommandResult(std::uint64_t clientId,
                             const IncomingMessage &message);
    std::string nextCmdIdLocked();
    void rotateLogIfNeededLocked(std::size_t incomingBytes) const;
    void log(const std::string &message) const;

    RobotManagerConfig config_;
    UdpServer udpServer_;
    TcpServer tcpServer_;

    mutable std::mutex mutex_;
    mutable std::mutex logMutex_;
    std::condition_variable monitorWake_;
    std::map<std::uint64_t, AuthenticationSession> authenticationSessions_;
    std::map<std::string, PendingCommand> pendingCommands_;
    IncomingMessage lastMessage_;
    std::uint64_t activeClientId_ = 0;
    std::string activeEndpoint_;
    bool motionUncertain_ = true;
    std::string activeMotionCmdId_;
    std::string commandSessionPrefix_;
    std::uint64_t commandSequence_ = 1;
    std::atomic_bool running_{false};
    std::thread monitorThread_;
    mutable std::ofstream logFile_;
    mutable std::uintmax_t logBytes_ = 0;
};

}  // namespace robot_control
