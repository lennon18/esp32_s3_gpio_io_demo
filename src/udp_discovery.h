#pragma once

#include <Arduino.h>
#include <WiFiUdp.h>

#include "json_protocol.h"

class UdpDiscovery {
public:
    struct Config {
        uint16_t localPort = 5001;
        uint16_t broadcastPort = 5001;
        uint32_t broadcastIntervalMs = 2000;
        uint32_t endpointTtlMs = 30000;
        size_t maxPacketLength = 256;
        const char *requestPayload = "DISCOVER_ROBOT";
    };

    bool begin();
    bool begin(const Config &config);
    void loop(bool wifiConnected, bool searchEnabled = true);

    bool hasEndpoint() const;
    RobotTcpEndpoint endpoint() const;
    uint32_t endpointAgeMs() const;
    void clearEndpoint();

private:
    bool ensureUdpStarted();
    void sendDiscovery(uint32_t nowMs);
    void receiveReplies(uint32_t nowMs);
    IPAddress broadcastAddress() const;

    WiFiUDP _udp;
    Config _config;
    bool _begun = false;
    bool _udpStarted = false;
    bool _hasEndpoint = false;
    RobotTcpEndpoint _endpoint = {};
    uint32_t _lastBroadcastMs = 0;
    uint32_t _endpointSeenMs = 0;
};
