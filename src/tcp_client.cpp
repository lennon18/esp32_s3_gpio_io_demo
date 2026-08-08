#include "tcp_client.h"

#include <WiFi.h>
#include <errno.h>
#include <fcntl.h>
#include <lwip/sockets.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <string.h>
#include <sys/select.h>
#include <unistd.h>

namespace {

bool elapsed(uint32_t nowMs, uint32_t sinceMs, uint32_t intervalMs)
{
    return static_cast<uint32_t>(nowMs - sinceMs) >= intervalMs;
}

bool timeReached(uint32_t nowMs, uint32_t deadlineMs)
{
    return static_cast<int32_t>(nowMs - deadlineMs) >= 0;
}

uint32_t ipAddressToHostOrder(const IPAddress &ip)
{
    return (static_cast<uint32_t>(ip[0]) << 24) |
           (static_cast<uint32_t>(ip[1]) << 16) |
           (static_cast<uint32_t>(ip[2]) << 8) |
           static_cast<uint32_t>(ip[3]);
}

bool setNonBlocking(int socketFd)
{
    int flags = fcntl(socketFd, F_GETFL, 0);
    if (flags < 0) {
        return false;
    }
    return fcntl(socketFd, F_SETFL, flags | O_NONBLOCK) == 0;
}

bool isWouldBlock()
{
    return errno == EWOULDBLOCK || errno == EAGAIN || errno == EINPROGRESS;
}

}  // namespace

bool RobotTcpClient::begin()
{
    Config config;
    return begin(config);
}

bool RobotTcpClient::begin(const Config &config)
{
    _config = config;
    if (_config.maxFrameLength == 0 || _config.maxFrameLength > sizeof(_rxBuffer)) {
        _config.maxFrameLength = sizeof(_rxBuffer);
    }

    _begun = true;
    _state = STATE_IDLE;
    _socket = -1;
    _rxLength = 0;
    _txLength = 0;
    _txOffset = 0;
    _statusRequested = false;
    return true;
}

void RobotTcpClient::loop(bool wifiConnected)
{
    if (!_begun) {
        return;
    }

    uint32_t nowMs = millis();
    if (!wifiConnected) {
        closeSocket(true);
        return;
    }

    switch (_state) {
    case STATE_IDLE:
        if (_serverKnown && timeReached(nowMs, _nextReconnectMs)) {
            startConnect(nowMs);
        }
        break;
    case STATE_CONNECTING:
        pollConnect(nowMs);
        break;
    case STATE_CONNECTED:
        pollConnected(nowMs);
        break;
    }
}

void RobotTcpClient::setServer(const RobotTcpEndpoint &endpoint)
{
    setServer(endpoint.ip, endpoint.port);
}

void RobotTcpClient::setServer(const IPAddress &ip, uint16_t port)
{
    if (port == 0) {
        return;
    }

    bool changed = !_serverKnown || _serverIp != ip || _serverPort != port;
    _serverIp = ip;
    _serverPort = port;
    _serverKnown = true;
    _connectFailures = 0;
    _nextReconnectMs = millis();
    if (changed) {
        closeSocket(false);
    }
}

void RobotTcpClient::clearServer()
{
    closeSocket(true);
}

bool RobotTcpClient::connected() const
{
    return _state == STATE_CONNECTED;
}

bool RobotTcpClient::connecting() const
{
    return _state == STATE_CONNECTING;
}

bool RobotTcpClient::hasServer() const
{
    return _serverKnown;
}

bool RobotTcpClient::needsDiscovery() const
{
    return !_serverKnown;
}

RobotTcpClient::State RobotTcpClient::state() const
{
    return _state;
}

void RobotTcpClient::onCommand(CommandHandler handler)
{
    _commandHandler = handler;
}

void RobotTcpClient::onStatus(StatusProvider provider)
{
    _statusProvider = provider;
}

bool RobotTcpClient::sendState(const char *cmdId, const char *state)
{
    char json[160];
    if (!JsonProtocol::buildReply(cmdId, state, json, sizeof(json))) {
        return false;
    }
    return queueJsonLine(json, true);
}

bool RobotTcpClient::sendStatus(const char *cmdId)
{
    if (_statusProvider == nullptr) {
        return false;
    }

    RobotStatusSnapshot status;
    status.state = "unknown";
    status.motor = "unknown";
    status.fault = 0;
    if (!_statusProvider(status)) {
        return false;
    }

    char json[192];
    if (!JsonProtocol::buildStatus(cmdId, status, json, sizeof(json))) {
        return false;
    }
    return queueJsonLine(json, cmdId != nullptr && cmdId[0] != '\0');
}

bool RobotTcpClient::sendHeartbeat()
{
    char json[128];
    if (!JsonProtocol::buildHeartbeat(millis(), json, sizeof(json))) {
        return false;
    }
    return queueJsonLine(json, false);
}

void RobotTcpClient::requestStatusPublish()
{
    _statusRequested = true;
}

void RobotTcpClient::disconnect()
{
    closeSocket(false);
    scheduleReconnect(millis());
}

void RobotTcpClient::startConnect(uint32_t nowMs)
{
    if (!_serverKnown || _serverPort == 0) {
        return;
    }

    closeSocket(false);

    _socket = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (_socket < 0) {
        scheduleReconnect(nowMs);
        return;
    }

    int enabled = 1;
    setsockopt(_socket, SOL_SOCKET, SO_KEEPALIVE, &enabled, sizeof(enabled));
    setsockopt(_socket, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled));

#ifdef TCP_KEEPIDLE
    int keepIdleSeconds = 10;
    setsockopt(_socket, IPPROTO_TCP, TCP_KEEPIDLE, &keepIdleSeconds, sizeof(keepIdleSeconds));
#endif
#ifdef TCP_KEEPINTVL
    int keepIntervalSeconds = 3;
    setsockopt(_socket, IPPROTO_TCP, TCP_KEEPINTVL, &keepIntervalSeconds, sizeof(keepIntervalSeconds));
#endif
#ifdef TCP_KEEPCNT
    int keepCount = 3;
    setsockopt(_socket, IPPROTO_TCP, TCP_KEEPCNT, &keepCount, sizeof(keepCount));
#endif

    if (!setNonBlocking(_socket)) {
        closeSocket(false);
        scheduleReconnect(nowMs);
        return;
    }

    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_port = htons(_serverPort);
    address.sin_addr.s_addr = htonl(ipAddressToHostOrder(_serverIp));

    int result = connect(_socket,
                         reinterpret_cast<sockaddr *>(&address),
                         sizeof(address));
    if (result == 0) {
        _state = STATE_CONNECTED;
        _connectFailures = 0;
        _lastRxMs = nowMs;
        _lastHeartbeatMs = nowMs;
        _lastStatusMs = nowMs;
        _statusRequested = true;
        return;
    }

    if (errno == EINPROGRESS || errno == EALREADY || errno == EWOULDBLOCK) {
        _state = STATE_CONNECTING;
        _connectStartedMs = nowMs;
        return;
    }

    closeSocket(false);
    scheduleReconnect(nowMs);
}

void RobotTcpClient::pollConnect(uint32_t nowMs)
{
    if (_socket < 0) {
        _state = STATE_IDLE;
        scheduleReconnect(nowMs);
        return;
    }

    fd_set writeSet;
    fd_set errorSet;
    FD_ZERO(&writeSet);
    FD_ZERO(&errorSet);
    FD_SET(_socket, &writeSet);
    FD_SET(_socket, &errorSet);

    timeval timeout = {};
    int ready = select(_socket + 1, nullptr, &writeSet, &errorSet, &timeout);
    if (ready > 0) {
        int socketError = 0;
        socklen_t socketErrorLength = sizeof(socketError);
        bool connectedNow =
            FD_ISSET(_socket, &writeSet) &&
            getsockopt(_socket,
                       SOL_SOCKET,
                       SO_ERROR,
                       &socketError,
                       &socketErrorLength) == 0 &&
            socketError == 0;
        if (connectedNow) {
            _state = STATE_CONNECTED;
            _connectFailures = 0;
            _lastRxMs = nowMs;
            _lastHeartbeatMs = nowMs;
            _lastStatusMs = nowMs;
            _rxLength = 0;
            _statusRequested = true;
            return;
        }

        closeSocket(false);
        scheduleReconnect(nowMs);
        return;
    }

    if (ready < 0 || elapsed(nowMs, _connectStartedMs, _config.connectTimeoutMs)) {
        closeSocket(false);
        scheduleReconnect(nowMs);
    }
}

void RobotTcpClient::pollConnected(uint32_t nowMs)
{
    if (_socket < 0 || socketHasError()) {
        disconnect();
        return;
    }

    if (!flushTx(nowMs)) {
        return;
    }
    receiveAvailable(nowMs);

    if (_state != STATE_CONNECTED) {
        return;
    }

    if (_rxLength > 0 &&
        _config.rxFrameTimeoutMs > 0 &&
        elapsed(nowMs, _rxStartedMs, _config.rxFrameTimeoutMs)) {
        disconnect();
        return;
    }

    if (_config.requireHeartbeatAck &&
        _config.heartbeatTimeoutMs > 0 &&
        elapsed(nowMs, _lastRxMs, _config.heartbeatTimeoutMs)) {
        disconnect();
        return;
    }

    publishHeartbeatIfDue(nowMs);
    publishPeriodicStatus(nowMs);
    flushTx(nowMs);
}

void RobotTcpClient::closeSocket(bool forgetServer)
{
    if (_socket >= 0) {
        ::close(_socket);
        _socket = -1;
    }

    _state = STATE_IDLE;
    _rxLength = 0;
    _txLength = 0;
    _txOffset = 0;
    _txCritical = false;

    if (forgetServer) {
        _serverKnown = false;
        _serverPort = 0;
        _connectFailures = 0;
    }
}

void RobotTcpClient::scheduleReconnect(uint32_t nowMs)
{
    _state = STATE_IDLE;
    _nextReconnectMs = nowMs + _config.reconnectIntervalMs;
    if (_connectFailures < 255) {
        ++_connectFailures;
    }

    if (_config.rediscoveryAfterFailures > 0 &&
        _connectFailures >= _config.rediscoveryAfterFailures) {
        closeSocket(true);
    }
}

bool RobotTcpClient::socketHasError() const
{
    if (_socket < 0) {
        return true;
    }

    fd_set errorSet;
    FD_ZERO(&errorSet);
    FD_SET(_socket, &errorSet);
    timeval timeout = {};
    int ready = select(_socket + 1, nullptr, nullptr, &errorSet, &timeout);
    return ready < 0 || (ready > 0 && FD_ISSET(_socket, &errorSet));
}

bool RobotTcpClient::queueJsonLine(const char *json, bool critical)
{
    if (_state != STATE_CONNECTED || json == nullptr) {
        return false;
    }

    uint32_t nowMs = millis();
    flushTx(nowMs);
    if (_txOffset < _txLength) {
        if (critical || _txCritical) {
            disconnect();
        }
        return false;
    }

    size_t jsonLength = strlen(json);
    if (jsonLength + 1 >= sizeof(_txBuffer)) {
        if (critical) {
            disconnect();
        }
        return false;
    }

    memcpy(_txBuffer, json, jsonLength);
    _txBuffer[jsonLength] = '\n';
    _txLength = jsonLength + 1;
    _txOffset = 0;
    _txCritical = critical;
    _txQueuedMs = nowMs;
    return flushTx(nowMs);
}

bool RobotTcpClient::flushTx(uint32_t nowMs)
{
    if (_state != STATE_CONNECTED || _socket < 0) {
        return false;
    }

    while (_txOffset < _txLength) {
        int sent = send(_socket,
                        _txBuffer + _txOffset,
                        _txLength - _txOffset,
                        0);
        if (sent > 0) {
            _txOffset += static_cast<size_t>(sent);
            continue;
        }

        if (sent < 0 && isWouldBlock()) {
            if (_config.txTimeoutMs > 0 &&
                elapsed(nowMs, _txQueuedMs, _config.txTimeoutMs)) {
                disconnect();
                return false;
            }
            return true;
        }

        disconnect();
        return false;
    }

    _txLength = 0;
    _txOffset = 0;
    _txCritical = false;
    return true;
}

void RobotTcpClient::receiveAvailable(uint32_t nowMs)
{
    char buffer[96];
    while (_state == STATE_CONNECTED) {
        int received = recv(_socket, buffer, sizeof(buffer), 0);
        if (received > 0) {
            _lastRxMs = nowMs;
            for (int i = 0; i < received; ++i) {
                appendReceivedByte(buffer[i], nowMs);
                if (_state != STATE_CONNECTED) {
                    return;
                }
            }
            continue;
        }

        if (received == 0) {
            disconnect();
            return;
        }

        if (isWouldBlock()) {
            return;
        }

        disconnect();
        return;
    }
}

void RobotTcpClient::appendReceivedByte(char value, uint32_t nowMs)
{
    if (value == '\n') {
        while (_rxLength > 0 && _rxBuffer[_rxLength - 1] == '\r') {
            --_rxLength;
        }
        _rxBuffer[_rxLength] = '\0';
        if (_rxLength > 0) {
            handleFrame(_rxBuffer, _rxLength);
        }
        _rxLength = 0;
        return;
    }

    if (_rxLength == 0) {
        _rxStartedMs = nowMs;
    }

    if (_rxLength >= _config.maxFrameLength - 1) {
        disconnect();
        return;
    }

    _rxBuffer[_rxLength++] = value;
}

void RobotTcpClient::handleFrame(const char *frame, size_t length)
{
    if (JsonProtocol::isHeartbeatAck(frame, length)) {
        return;
    }

    RobotCommandMessage message = {};
    char error[64] = {};
    if (!JsonProtocol::parseCommand(frame, length, message, error, sizeof(error))) {
        sendState(message.cmdId[0] != '\0' ? message.cmdId : "", "invalid_command");
        return;
    }

    if (message.command == ROBOT_COMMAND_QUERY_STATUS) {
        if (!sendStatus(message.cmdId)) {
            sendState(message.cmdId, "unknown");
        }
        return;
    }

    char state[ROBOT_STATE_MAX_LEN + 1] = "unsupported";
    bool handled = false;
    if (_commandHandler != nullptr) {
        handled = _commandHandler(message, state, sizeof(state));
    }
    if (!handled) {
        snprintf(state, sizeof(state), "%s", "unsupported");
    }

    sendState(message.cmdId, state);
    _statusRequested = true;
}

void RobotTcpClient::publishPeriodicStatus(uint32_t nowMs)
{
    if (_statusProvider == nullptr || _config.statusIntervalMs == 0) {
        return;
    }

    if (_statusRequested || elapsed(nowMs, _lastStatusMs, _config.statusIntervalMs)) {
        if (sendStatus(nullptr)) {
            _lastStatusMs = nowMs;
            _statusRequested = false;
        }
    }
}

void RobotTcpClient::publishHeartbeatIfDue(uint32_t nowMs)
{
    if (_config.heartbeatIntervalMs == 0) {
        return;
    }

    if (elapsed(nowMs, _lastHeartbeatMs, _config.heartbeatIntervalMs)) {
        if (sendHeartbeat()) {
            _lastHeartbeatMs = nowMs;
        }
    }
}
