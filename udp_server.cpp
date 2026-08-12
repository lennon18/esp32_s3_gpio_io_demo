#include "udp_server.h"

#include "json_protocol.h"

#include <array>
#include <cstring>
#include <sstream>

#include <ws2tcpip.h>

namespace robot_control {
namespace {

std::string endpointToString(const sockaddr_in &address)
{
    char ip[INET_ADDRSTRLEN] = {};
    inet_ntop(AF_INET, &address.sin_addr, ip, sizeof(ip));
    std::ostringstream out;
    out << ip << ":" << ntohs(address.sin_port);
    return out.str();
}

bool isDiscoveryRequest(const char *data, int length)
{
    static constexpr char request[] = "DISCOVER_ROBOT";
    return data != nullptr &&
           length == static_cast<int>(sizeof(request) - 1U) &&
           std::memcmp(data, request, sizeof(request) - 1U) == 0;
}

}  // namespace

UdpServer::~UdpServer()
{
    stop();
}

void UdpServer::setLogCallback(LogCallback callback)
{
    logCallback_ = std::move(callback);
}

bool UdpServer::start(std::uint16_t listenPort, std::uint16_t tcpPort)
{
    if (running_) {
        return true;
    }

    listenPort_ = listenPort;
    tcpPort_ = tcpPort;
    socket_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (socket_ == INVALID_SOCKET) {
        log("UDP socket create failed: " + std::to_string(WSAGetLastError()));
        return false;
    }

    BOOL exclusive = TRUE;
    if (setsockopt(socket_,
                   SOL_SOCKET,
                   SO_EXCLUSIVEADDRUSE,
                   reinterpret_cast<const char *>(&exclusive),
                   sizeof(exclusive)) == SOCKET_ERROR) {
        log("UDP exclusive bind setup failed: " +
            std::to_string(WSAGetLastError()));
        closesocket(socket_);
        socket_ = INVALID_SOCKET;
        return false;
    }

    sockaddr_in local = {};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port = htons(listenPort_);

    if (bind(socket_, reinterpret_cast<sockaddr *>(&local), sizeof(local)) ==
        SOCKET_ERROR) {
        log("UDP bind failed on port " + std::to_string(listenPort_) +
            ": " + std::to_string(WSAGetLastError()));
        closesocket(socket_);
        socket_ = INVALID_SOCKET;
        return false;
    }

    running_ = true;
    worker_ = std::thread(&UdpServer::run, this);
    log("UDP discovery server listening on 0.0.0.0:" +
        std::to_string(listenPort_));
    return true;
}

void UdpServer::stop()
{
    if (!running_.exchange(false)) {
        return;
    }

    if (socket_ != INVALID_SOCKET) {
        closesocket(socket_);
        socket_ = INVALID_SOCKET;
    }
    if (worker_.joinable()) {
        worker_.join();
    }
    log("UDP discovery server stopped");
}

bool UdpServer::isRunning() const
{
    return running_;
}

void UdpServer::run()
{
    std::array<char, 512> buffer{};
    const std::string reply = JsonProtocol::buildDiscoveryReply(tcpPort_);

    while (running_) {
        fd_set readSet;
        FD_ZERO(&readSet);
        FD_SET(socket_, &readSet);

        timeval timeout{};
        timeout.tv_sec = 0;
        timeout.tv_usec = 200000;

        int ready = select(0, &readSet, nullptr, nullptr, &timeout);
        if (!running_) {
            break;
        }
        if (ready <= 0) {
            continue;
        }

        sockaddr_in sender{};
        int senderSize = sizeof(sender);
        int length = recvfrom(socket_,
                              buffer.data(),
                              static_cast<int>(buffer.size() - 1),
                              0,
                              reinterpret_cast<sockaddr *>(&sender),
                              &senderSize);
        if (length <= 0) {
            int error = WSAGetLastError();
            if (running_) {
                log("UDP recvfrom failed: " + std::to_string(error));
            }
            continue;
        }

        if (!isDiscoveryRequest(buffer.data(), length)) {
            continue;
        }

        std::string endpoint = endpointToString(sender);
        int sent = sendto(socket_,
                          reply.data(),
                          static_cast<int>(reply.size()),
                          0,
                          reinterpret_cast<sockaddr *>(&sender),
                          senderSize);
        if (sent != static_cast<int>(reply.size())) {
            log("UDP discovery reply failed for " + endpoint +
                ": " + std::to_string(WSAGetLastError()));
            continue;
        }
        log("UDP discovery from " + endpoint + ", replied " + reply);
    }
}

void UdpServer::log(const std::string &message) const
{
    if (logCallback_) {
        logCallback_(message);
    }
}

}  // namespace robot_control
