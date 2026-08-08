#pragma once

#include <Arduino.h>
#include <IPAddress.h>

#include "json_protocol.h"

class RobotTcpClient {
public:
    enum State {
        STATE_IDLE = 0,
        STATE_CONNECTING,
        STATE_CONNECTED,
    };

    struct Config {
        uint32_t reconnectIntervalMs = 2000;
        uint32_t connectTimeoutMs = 3000;
        uint32_t heartbeatIntervalMs = 5000;
        uint32_t heartbeatTimeoutMs = 30000;
        uint32_t statusIntervalMs = 5000;
        uint32_t txTimeoutMs = 3000;
        uint32_t rxFrameTimeoutMs = 3000;
        uint8_t rediscoveryAfterFailures = 3;
        size_t maxFrameLength = 512;
        bool requireHeartbeatAck = true;
    };

    typedef bool (*CommandHandler)(const RobotCommandMessage &message,
                                   char *state,
                                   size_t stateSize);
    typedef bool (*StatusProvider)(RobotStatusSnapshot &status);

    bool begin();
    bool begin(const Config &config);
    void loop(bool wifiConnected);

    void setServer(const RobotTcpEndpoint &endpoint);
    void setServer(const IPAddress &ip, uint16_t port);
    void clearServer();

    bool connected() const;
    bool connecting() const;
    bool hasServer() const;
    bool needsDiscovery() const;
    State state() const;

    void onCommand(CommandHandler handler);
    void onStatus(StatusProvider provider);

    bool sendState(const char *cmdId, const char *state);
    bool sendStatus(const char *cmdId = nullptr);
    bool sendHeartbeat();
    void requestStatusPublish();
    void disconnect();

private:
    void startConnect(uint32_t nowMs);
    void pollConnect(uint32_t nowMs);
    void pollConnected(uint32_t nowMs);
    void closeSocket(bool forgetServer);
    void scheduleReconnect(uint32_t nowMs);

    bool socketHasError() const;
    bool queueJsonLine(const char *json, bool critical);
    bool flushTx(uint32_t nowMs);
    void receiveAvailable(uint32_t nowMs);
    void appendReceivedByte(char value, uint32_t nowMs);
    void handleFrame(const char *frame, size_t length);
    void publishPeriodicStatus(uint32_t nowMs);
    void publishHeartbeatIfDue(uint32_t nowMs);

    int _socket = -1;
    State _state = STATE_IDLE;
    Config _config;
    bool _begun = false;
    bool _serverKnown = false;
    IPAddress _serverIp;
    uint16_t _serverPort = 0;
    uint8_t _connectFailures = 0;

    CommandHandler _commandHandler = nullptr;
    StatusProvider _statusProvider = nullptr;

    char _rxBuffer[512];
    size_t _rxLength = 0;
    uint32_t _rxStartedMs = 0;

    char _txBuffer[512];
    size_t _txLength = 0;
    size_t _txOffset = 0;
    bool _txCritical = false;
    uint32_t _txQueuedMs = 0;

    uint32_t _connectStartedMs = 0;
    uint32_t _nextReconnectMs = 0;
    uint32_t _lastRxMs = 0;
    uint32_t _lastHeartbeatMs = 0;
    uint32_t _lastStatusMs = 0;
    bool _statusRequested = false;
};
