#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

#include <winsock2.h>

namespace robot_control {

class UdpServer {
public:
    using LogCallback = std::function<void(const std::string &)>;

    UdpServer() = default;
    ~UdpServer();

    UdpServer(const UdpServer &) = delete;
    UdpServer &operator=(const UdpServer &) = delete;

    void setLogCallback(LogCallback callback);

    bool start(std::uint16_t listenPort, std::uint16_t tcpPort);
    void stop();
    bool isRunning() const;

private:
    void run();
    void log(const std::string &message) const;

    std::atomic_bool running_{false};
    SOCKET socket_{INVALID_SOCKET};
    std::thread worker_;
    std::uint16_t listenPort_{0};
    std::uint16_t tcpPort_{0};
    LogCallback logCallback_;
};

}  // namespace robot_control
