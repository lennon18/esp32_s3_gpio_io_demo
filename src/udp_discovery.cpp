#include "udp_discovery.h"

#include <WiFi.h>
#include <string.h>

namespace {

bool elapsed(uint32_t nowMs, uint32_t sinceMs, uint32_t intervalMs)
{
    return static_cast<uint32_t>(nowMs - sinceMs) >= intervalMs;
}

}  // namespace

bool UdpDiscovery::begin()
{
    Config config;
    return begin(config);
}

bool UdpDiscovery::begin(const Config &config)
{
    _config = config;
    _begun = true;
    _udpStarted = false;
    _hasEndpoint = false;
    _lastBroadcastMs = 0;
    _endpointSeenMs = 0;
    memset(&_endpoint, 0, sizeof(_endpoint));
    return true;
}

void UdpDiscovery::loop(bool wifiConnected, bool searchEnabled)
{
    if (!_begun) {
        return;
    }

    uint32_t nowMs = millis();
    if (!wifiConnected) {
        if (_udpStarted) {
            _udp.stop();
            _udpStarted = false;
        }
        clearEndpoint();
        return;
    }

    if (!ensureUdpStarted()) {
        return;
    }

    receiveReplies(nowMs);

    if (_hasEndpoint &&
        _config.endpointTtlMs > 0 &&
        elapsed(nowMs, _endpointSeenMs, _config.endpointTtlMs) &&
        searchEnabled) {
        clearEndpoint();
    }

    if (searchEnabled &&
        (!_hasEndpoint || elapsed(nowMs,
                                  _lastBroadcastMs,
                                  _config.broadcastIntervalMs))) {
        sendDiscovery(nowMs);
    }
}

bool UdpDiscovery::hasEndpoint() const
{
    return _hasEndpoint;
}

RobotTcpEndpoint UdpDiscovery::endpoint() const
{
    return _endpoint;
}

uint32_t UdpDiscovery::endpointAgeMs() const
{
    if (!_hasEndpoint) {
        return 0;
    }
    return static_cast<uint32_t>(millis() - _endpointSeenMs);
}

void UdpDiscovery::clearEndpoint()
{
    _hasEndpoint = false;
    _endpointSeenMs = 0;
    memset(&_endpoint, 0, sizeof(_endpoint));
}

bool UdpDiscovery::ensureUdpStarted()
{
    if (_udpStarted) {
        return true;
    }

    _udpStarted = _udp.begin(_config.localPort) != 0;
    return _udpStarted;
}

void UdpDiscovery::sendDiscovery(uint32_t nowMs)
{
    const char *payload = _config.requestPayload != nullptr
                              ? _config.requestPayload
                              : "DISCOVER_ROBOT";
    IPAddress target = broadcastAddress();

    _udp.beginPacket(target, _config.broadcastPort);
    _udp.write(reinterpret_cast<const uint8_t *>(payload), strlen(payload));
    _udp.endPacket();

    _lastBroadcastMs = nowMs;
}

void UdpDiscovery::receiveReplies(uint32_t nowMs)
{
    char packet[257];
    size_t maxLength = _config.maxPacketLength;
    if (maxLength == 0 || maxLength >= sizeof(packet)) {
        maxLength = sizeof(packet) - 1;
    }

    while (true) {
        int packetSize = _udp.parsePacket();
        if (packetSize <= 0) {
            break;
        }

        int bytesToRead = packetSize;
        if (bytesToRead > static_cast<int>(maxLength)) {
            bytesToRead = static_cast<int>(maxLength);
        }

        int length = _udp.read(packet, bytesToRead);
        if (length < 0) {
            length = 0;
        }
        packet[length] = '\0';

        while (_udp.available() > 0) {
            _udp.read();
        }

        RobotTcpEndpoint parsed = {};
        char error[64] = {};
        if (JsonProtocol::parseDiscoveryReply(packet,
                                              static_cast<size_t>(length),
                                              _udp.remoteIP(),
                                              parsed,
                                              error,
                                              sizeof(error))) {
            _endpoint = parsed;
            _hasEndpoint = true;
            _endpointSeenMs = nowMs;
        }
    }
}

IPAddress UdpDiscovery::broadcastAddress() const
{
    IPAddress ip = WiFi.localIP();
    IPAddress mask = WiFi.subnetMask();
    return IPAddress(static_cast<uint8_t>(ip[0] | ~mask[0]),
                     static_cast<uint8_t>(ip[1] | ~mask[1]),
                     static_cast<uint8_t>(ip[2] | ~mask[2]),
                     static_cast<uint8_t>(ip[3] | ~mask[3]));
}
