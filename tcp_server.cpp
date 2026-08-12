#include "tcp_server.h"

#include <array>
#include <sstream>

#include <mstcpip.h>
#include <ws2tcpip.h>

namespace robot_control {
namespace {

constexpr std::size_t kMaxFrameLength = 4096U;
constexpr std::size_t kMaxClients = 4U;

std::string endpointToString(const sockaddr_in &address)
{
    char ip[INET_ADDRSTRLEN] = {};
    inet_ntop(AF_INET, &address.sin_addr, ip, sizeof(ip));
    std::ostringstream out;
    out << ip << ":" << ntohs(address.sin_port);
    return out.str();
}

void configureClientSocket(SOCKET socketHandle)
{
    BOOL keepAlive = TRUE;
    BOOL noDelay = TRUE;
    DWORD timeoutMs = 3000;

    setsockopt(socketHandle,
               SOL_SOCKET,
               SO_KEEPALIVE,
               reinterpret_cast<const char *>(&keepAlive),
               sizeof(keepAlive));
    setsockopt(socketHandle,
               IPPROTO_TCP,
               TCP_NODELAY,
               reinterpret_cast<const char *>(&noDelay),
               sizeof(noDelay));
    setsockopt(socketHandle,
               SOL_SOCKET,
               SO_SNDTIMEO,
               reinterpret_cast<const char *>(&timeoutMs),
               sizeof(timeoutMs));
    setsockopt(socketHandle,
               SOL_SOCKET,
               SO_RCVTIMEO,
               reinterpret_cast<const char *>(&timeoutMs),
               sizeof(timeoutMs));
}

bool sendAll(SOCKET socketHandle, const std::string &data)
{
    std::size_t offset = 0;
    while (offset < data.size()) {
        int sent = send(socketHandle,
                        data.data() + offset,
                        static_cast<int>(data.size() - offset),
                        0);
        if (sent <= 0) {
            return false;
        }
        offset += static_cast<std::size_t>(sent);
    }
    return true;
}

std::string withNewline(std::string line)
{
    if (line.empty() || line.back() != '\n') {
        line.push_back('\n');
    }
    return line;
}

}  // namespace

TcpServer::~TcpServer()
{
    stop();
}

void TcpServer::setMessageCallback(MessageCallback callback)
{
    messageCallback_ = std::move(callback);
}

void TcpServer::setClientConnectedCallback(ClientCallback callback)
{
    clientConnectedCallback_ = std::move(callback);
}

void TcpServer::setClientDisconnectedCallback(ClientCallback callback)
{
    clientDisconnectedCallback_ = std::move(callback);
}

void TcpServer::setLogCallback(LogCallback callback)
{
    logCallback_ = std::move(callback);
}

bool TcpServer::start(std::uint16_t port)
{
    if (running_) {
        return true;
    }

    port_ = port;
    listenSocket_ = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (listenSocket_ == INVALID_SOCKET) {
        log("TCP socket create failed: " + std::to_string(WSAGetLastError()));
        return false;
    }

    BOOL exclusive = TRUE;
    if (setsockopt(listenSocket_,
                   SOL_SOCKET,
                   SO_EXCLUSIVEADDRUSE,
                   reinterpret_cast<const char *>(&exclusive),
                   sizeof(exclusive)) == SOCKET_ERROR) {
        log("TCP exclusive bind setup failed: " +
            std::to_string(WSAGetLastError()));
        closesocket(listenSocket_);
        listenSocket_ = INVALID_SOCKET;
        return false;
    }

    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port = htons(port_);

    if (bind(listenSocket_,
             reinterpret_cast<sockaddr *>(&local),
             sizeof(local)) == SOCKET_ERROR) {
        log("TCP bind failed on port " + std::to_string(port_) +
            ": " + std::to_string(WSAGetLastError()));
        closesocket(listenSocket_);
        listenSocket_ = INVALID_SOCKET;
        return false;
    }

    if (listen(listenSocket_, SOMAXCONN) == SOCKET_ERROR) {
        log("TCP listen failed: " + std::to_string(WSAGetLastError()));
        closesocket(listenSocket_);
        listenSocket_ = INVALID_SOCKET;
        return false;
    }

    running_ = true;
    worker_ = std::thread(&TcpServer::run, this);
    log("TCP server listening on 0.0.0.0:" + std::to_string(port_));
    return true;
}

void TcpServer::stop()
{
    if (!running_.exchange(false)) {
        return;
    }

    if (listenSocket_ != INVALID_SOCKET) {
        closesocket(listenSocket_);
        listenSocket_ = INVALID_SOCKET;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closeAllClientsLocked();
    }
    if (worker_.joinable()) {
        worker_.join();
    }
    log("TCP server stopped");
}

bool TcpServer::sendLine(std::uint64_t clientId, const std::string &line)
{
    bool ok = false;
    bool disconnected = false;
    std::string endpoint;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = clients_.find(clientId);
        if (it == clients_.end()) {
            return false;
        }
        ok = sendAll(it->second.socket, withNewline(line));
        if (!ok) {
            closeClientLocked(clientId, endpoint);
            disconnected = true;
        }
    }

    if (disconnected) {
        log("TCP send failed; disconnected client " + endpoint);
        if (clientDisconnectedCallback_) {
            clientDisconnectedCallback_(clientId, endpoint);
        }
    }
    return ok;
}

bool TcpServer::sendLineToActiveClient(const std::string &line)
{
    std::uint64_t clientId = activeClientId();
    if (clientId == 0) {
        return false;
    }
    return sendLine(clientId, line);
}

void TcpServer::disconnectClient(std::uint64_t clientId)
{
    std::string endpoint;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closeClientLocked(clientId, endpoint);
    }
    if (endpoint.empty()) {
        return;
    }

    log("TCP client disconnected by server: client=" +
        std::to_string(clientId) + " endpoint=" + endpoint);
    if (clientDisconnectedCallback_) {
        clientDisconnectedCallback_(clientId, endpoint);
    }
}

bool TcpServer::hasClient() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return !clients_.empty();
}

std::uint64_t TcpServer::activeClientId() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return activeClientId_;
}

std::vector<TcpClientInfo> TcpServer::clients() const
{
    std::vector<TcpClientInfo> out;
    std::lock_guard<std::mutex> lock(mutex_);
    out.reserve(clients_.size());
    for (const auto &entry : clients_) {
        out.push_back(entry.second.info);
    }
    return out;
}

void TcpServer::run()
{
    while (running_) {
        fd_set readSet;
        FD_ZERO(&readSet);
        FD_SET(listenSocket_, &readSet);

        std::vector<std::uint64_t> clientIds;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            clientIds.reserve(clients_.size());
            for (const auto &entry : clients_) {
                FD_SET(entry.second.socket, &readSet);
                clientIds.push_back(entry.first);
            }
        }

        timeval timeout{};
        timeout.tv_sec = 0;
        timeout.tv_usec = 200000;

        int ready = select(0, &readSet, nullptr, nullptr, &timeout);
        if (!running_) {
            break;
        }
        if (ready == SOCKET_ERROR) {
            log("TCP select failed: " + std::to_string(WSAGetLastError()));
            continue;
        }

        std::vector<std::pair<std::uint64_t, std::string>> frames;

        if (ready > 0 && FD_ISSET(listenSocket_, &readSet)) {
            acceptClient();
        }

        for (std::uint64_t id : clientIds) {
            SOCKET socketHandle = INVALID_SOCKET;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                auto it = clients_.find(id);
                if (it != clients_.end()) {
                    socketHandle = it->second.socket;
                }
            }
            if (socketHandle != INVALID_SOCKET &&
                FD_ISSET(socketHandle, &readSet)) {
                receiveFromClient(id, frames);
            }
        }

        for (const auto &frame : frames) {
            if (messageCallback_) {
                messageCallback_(frame.first, frame.second);
            }
        }

        checkTimeouts();
    }
}

void TcpServer::acceptClient()
{
    sockaddr_in remote{};
    int remoteSize = sizeof(remote);
    SOCKET clientSocket = accept(listenSocket_,
                                 reinterpret_cast<sockaddr *>(&remote),
                                 &remoteSize);
    if (clientSocket == INVALID_SOCKET) {
        return;
    }

    configureClientSocket(clientSocket);

    ClientSession session;
    session.socket = clientSocket;
    session.info.id = nextClientId_++;
    session.info.endpoint = endpointToString(remote);
    session.info.connectedAt = std::chrono::steady_clock::now();
    session.info.lastRx = session.info.connectedAt;

    std::uint64_t id = session.info.id;
    std::string endpoint = session.info.endpoint;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (clients_.size() >= kMaxClients) {
            closesocket(clientSocket);
            log("TCP connection limit reached; rejected " + endpoint);
            return;
        }
        clients_.emplace(id, std::move(session));
        activeClientId_ = id;
    }

    log("ESP32 TCP connected: client=" + std::to_string(id) +
        " endpoint=" + endpoint);
    if (clientConnectedCallback_) {
        clientConnectedCallback_(id, endpoint);
    }
}

void TcpServer::receiveFromClient(
    std::uint64_t clientId,
    std::vector<std::pair<std::uint64_t, std::string>> &frames)
{
    std::array<char, 1024> buffer{};
    SOCKET socketHandle = INVALID_SOCKET;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = clients_.find(clientId);
        if (it == clients_.end()) {
            return;
        }
        socketHandle = it->second.socket;
    }

    int received = recv(socketHandle,
                        buffer.data(),
                        static_cast<int>(buffer.size()),
                        0);
    if (received <= 0) {
        std::string endpoint;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closeClientLocked(clientId, endpoint);
        }
        log("ESP32 TCP disconnected: client=" + std::to_string(clientId) +
            " endpoint=" + endpoint);
        if (clientDisconnectedCallback_) {
            clientDisconnectedCallback_(clientId, endpoint);
        }
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    auto it = clients_.find(clientId);
    if (it == clients_.end()) {
        return;
    }

    it->second.info.lastRx = std::chrono::steady_clock::now();
    for (int i = 0; i < received; ++i) {
        char c = buffer[static_cast<std::size_t>(i)];
        if (c == '\n') {
            if (it->second.discardingFrame) {
                it->second.discardingFrame = false;
                it->second.rxBuffer.clear();
                frames.emplace_back(clientId, std::string{});
                continue;
            }
            while (!it->second.rxBuffer.empty() &&
                   it->second.rxBuffer.back() == '\r') {
                it->second.rxBuffer.pop_back();
            }
            if (!it->second.rxBuffer.empty()) {
                frames.emplace_back(clientId, it->second.rxBuffer);
            }
            it->second.rxBuffer.clear();
            continue;
        }

        if (it->second.discardingFrame) {
            continue;
        }

        if (it->second.rxBuffer.size() >= kMaxFrameLength) {
            it->second.rxBuffer.clear();
            it->second.discardingFrame = true;
            log("TCP frame too long; discarding until newline for client " +
                std::to_string(clientId));
            continue;
        }

        it->second.rxBuffer.push_back(c);
    }
}

void TcpServer::closeClientLocked(std::uint64_t clientId,
                                  std::string &endpoint)
{
    auto it = clients_.find(clientId);
    if (it == clients_.end()) {
        endpoint.clear();
        return;
    }

    endpoint = it->second.info.endpoint;
    closesocket(it->second.socket);
    clients_.erase(it);

    if (activeClientId_ == clientId) {
        activeClientId_ = clients_.empty() ? 0 : clients_.rbegin()->first;
    }
}

void TcpServer::closeAllClientsLocked()
{
    for (auto &entry : clients_) {
        closesocket(entry.second.socket);
    }
    clients_.clear();
    activeClientId_ = 0;
}

void TcpServer::checkTimeouts()
{
    std::vector<std::pair<std::uint64_t, std::string>> disconnected;
    const auto now = std::chrono::steady_clock::now();

    {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<std::uint64_t> expired;
        for (const auto &entry : clients_) {
            if (now - entry.second.info.lastRx > clientTimeout_) {
                expired.push_back(entry.first);
            }
        }
        for (std::uint64_t id : expired) {
            std::string endpoint;
            closeClientLocked(id, endpoint);
            disconnected.emplace_back(id, endpoint);
        }
    }

    for (const auto &entry : disconnected) {
        log("TCP client timeout: client=" + std::to_string(entry.first) +
            " endpoint=" + entry.second);
        if (clientDisconnectedCallback_) {
            clientDisconnectedCallback_(entry.first, entry.second);
        }
    }
}

void TcpServer::log(const std::string &message) const
{
    if (logCallback_) {
        logCallback_(message);
    }
}

}  // namespace robot_control
