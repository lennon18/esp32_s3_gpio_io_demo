#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <winsock2.h>

namespace robot_control {

struct TcpClientInfo {
    std::uint64_t id = 0;
    std::string endpoint;
    std::chrono::steady_clock::time_point connectedAt{};
    std::chrono::steady_clock::time_point lastRx{};
};

class TcpServer {
public:
    using MessageCallback =
        std::function<void(std::uint64_t clientId, const std::string &line)>;
    using ClientCallback =
        std::function<void(std::uint64_t clientId, const std::string &endpoint)>;
    using LogCallback = std::function<void(const std::string &)>;

    TcpServer() = default;
    ~TcpServer();

    TcpServer(const TcpServer &) = delete;
    TcpServer &operator=(const TcpServer &) = delete;

    void setMessageCallback(MessageCallback callback);
    void setClientConnectedCallback(ClientCallback callback);
    void setClientDisconnectedCallback(ClientCallback callback);
    void setLogCallback(LogCallback callback);

    bool start(std::uint16_t port);
    void stop();

    bool sendLine(std::uint64_t clientId, const std::string &line);
    bool sendLineToActiveClient(const std::string &line);
    void disconnectClient(std::uint64_t clientId);

    bool hasClient() const;
    std::uint64_t activeClientId() const;
    std::vector<TcpClientInfo> clients() const;

private:
    struct ClientSession {
        SOCKET socket = INVALID_SOCKET;
        TcpClientInfo info;
        std::string rxBuffer;
        bool discardingFrame = false;
    };

    void run();
    void acceptClient();
    void receiveFromClient(std::uint64_t clientId,
                           std::vector<std::pair<std::uint64_t, std::string>>
                               &frames);
    void closeClientLocked(std::uint64_t clientId,
                           std::string &endpoint);
    void closeAllClientsLocked();
    void checkTimeouts();
    void log(const std::string &message) const;

    std::atomic_bool running_{false};
    SOCKET listenSocket_{INVALID_SOCKET};
    std::thread worker_;
    std::uint16_t port_{0};

    mutable std::mutex mutex_;
    std::map<std::uint64_t, ClientSession> clients_;
    std::uint64_t activeClientId_{0};
    std::uint64_t nextClientId_{1};

    MessageCallback messageCallback_;
    ClientCallback clientConnectedCallback_;
    ClientCallback clientDisconnectedCallback_;
    LogCallback logCallback_;

    std::chrono::milliseconds clientTimeout_{35000};
};

}  // namespace robot_control
