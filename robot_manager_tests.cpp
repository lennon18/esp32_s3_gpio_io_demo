#include "auth_crypto.h"
#include "json_protocol.h"
#include "robot_manager.h"

#include <chrono>
#include <filesystem>
#include <future>
#include <iostream>
#include <string>
#include <thread>

#include <winsock2.h>
#include <ws2tcpip.h>

namespace {

constexpr const char *kTestPsk =
    "0123456789abcdef0123456789abcdef"
    "0123456789abcdef0123456789abcdef";
constexpr const char *kClientNonce =
    "00112233445566778899aabbccddeeff";

int failures = 0;

void check(bool condition, const std::string &name)
{
    if (!condition) {
        std::cerr << "FAILED: " << name << "\n";
        ++failures;
    }
}

SOCKET connectTcp(std::uint16_t port)
{
    SOCKET socketHandle = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (socketHandle == INVALID_SOCKET) {
        return INVALID_SOCKET;
    }

    DWORD timeoutMs = 3000;
    setsockopt(socketHandle,
               SOL_SOCKET,
               SO_RCVTIMEO,
               reinterpret_cast<const char *>(&timeoutMs),
               sizeof(timeoutMs));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &address.sin_addr);
    if (connect(socketHandle,
                reinterpret_cast<sockaddr *>(&address),
                sizeof(address)) == SOCKET_ERROR) {
        closesocket(socketHandle);
        return INVALID_SOCKET;
    }
    return socketHandle;
}

bool sendLine(SOCKET socketHandle, std::string line)
{
    line.push_back('\n');
    std::size_t offset = 0;
    while (offset < line.size()) {
        const int sent = send(socketHandle,
                              line.data() + offset,
                              static_cast<int>(line.size() - offset),
                              0);
        if (sent <= 0) {
            return false;
        }
        offset += static_cast<std::size_t>(sent);
    }
    return true;
}

bool receiveLine(SOCKET socketHandle, std::string &line)
{
    line.clear();
    while (line.size() < 4096U) {
        char value = 0;
        const int received = recv(socketHandle, &value, 1, 0);
        if (received <= 0) {
            return false;
        }
        if (value == '\n') {
            return !line.empty();
        }
        if (value != '\r') {
            line.push_back(value);
        }
    }
    return false;
}

bool authenticate(SOCKET socketHandle)
{
    if (!sendLine(socketHandle,
                  std::string("{\"type\":\"auth_hello\","
                              "\"client_nonce\":\"") +
                      kClientNonce + "\"}")) {
        return false;
    }

    std::string line;
    if (!receiveLine(socketHandle, line)) {
        return false;
    }
    robot_control::IncomingMessage challenge;
    std::string error;
    if (!robot_control::JsonProtocol::parseIncoming(
            line, challenge, error) ||
        challenge.type != robot_control::IncomingType::AuthChallenge ||
        challenge.clientNonce != kClientNonce) {
        return false;
    }

    std::string expectedServerProof;
    if (!robot_control::AuthCrypto::buildProof(kTestPsk,
                                                "server",
                                                kClientNonce,
                                                challenge.serverNonce,
                                                expectedServerProof) ||
        !robot_control::AuthCrypto::constantTimeEqual(
            expectedServerProof, challenge.serverProof)) {
        return false;
    }

    std::string clientProof;
    if (!robot_control::AuthCrypto::buildProof(kTestPsk,
                                                "client",
                                                kClientNonce,
                                                challenge.serverNonce,
                                                clientProof) ||
        !sendLine(socketHandle,
                  "{\"type\":\"auth_response\",\"client_proof\":\"" +
                      clientProof + "\"}")) {
        return false;
    }

    if (!receiveLine(socketHandle, line)) {
        return false;
    }
    robot_control::IncomingMessage result;
    return robot_control::JsonProtocol::parseIncoming(line, result, error) &&
           result.type == robot_control::IncomingType::AuthOk;
}

bool waitForConnection(robot_control::RobotManager &manager,
                       bool expected,
                       int attempts = 80)
{
    for (int attempt = 0; attempt < attempts; ++attempt) {
        if (manager.isConnected() == expected) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    return false;
}

bool waitForMotionKnown(robot_control::RobotManager &manager)
{
    for (int attempt = 0; attempt < 80; ++attempt) {
        if (!manager.connection().motionUncertain) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    return false;
}

bool parseCommand(const std::string &json,
                  std::string &cmdId,
                  std::string &command)
{
    robot_control::IncomingMessage message;
    std::string error;
    if (!robot_control::JsonProtocol::parseIncoming(json, message, error) ||
        message.type != robot_control::IncomingType::Command) {
        return false;
    }
    cmdId = message.cmdId;
    command = message.command;
    return true;
}

void testUdpDiscovery(std::uint16_t udpPort)
{
    SOCKET socketHandle = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    check(socketHandle != INVALID_SOCKET, "UDP test socket created");
    if (socketHandle == INVALID_SOCKET) {
        return;
    }

    DWORD timeoutMs = 2000;
    setsockopt(socketHandle,
               SOL_SOCKET,
               SO_RCVTIMEO,
               reinterpret_cast<const char *>(&timeoutMs),
               sizeof(timeoutMs));

    sockaddr_in target{};
    target.sin_family = AF_INET;
    target.sin_port = htons(udpPort);
    inet_pton(AF_INET, "127.0.0.1", &target.sin_addr);
    const std::string request = "DISCOVER_ROBOT";
    const int sent = sendto(socketHandle,
                            request.data(),
                            static_cast<int>(request.size()),
                            0,
                            reinterpret_cast<sockaddr *>(&target),
                            sizeof(target));
    check(sent == static_cast<int>(request.size()), "UDP discovery sent");

    char reply[256]{};
    sockaddr_in sender{};
    int senderSize = sizeof(sender);
    const int received = recvfrom(socketHandle,
                                  reply,
                                  sizeof(reply) - 1,
                                  0,
                                  reinterpret_cast<sockaddr *>(&sender),
                                  &senderSize);
    check(received > 0, "UDP discovery reply received");
    if (received > 0) {
        const std::string payload(reply, reply + received);
        check(payload ==
                  "{\"type\":\"robot_master\",\"tcp_port\":38888}",
              "UDP discovery reply content");
    }
    closesocket(socketHandle);
}

}  // namespace

int main()
{
    WSADATA wsaData{};
    check(WSAStartup(MAKEWORD(2, 2), &wsaData) == 0, "WSAStartup");
    if (failures != 0) {
        return 1;
    }

    robot_control::RobotManagerConfig config;
    config.udpPort = 35000;
    config.tcpPort = 38888;
    config.acknowledgementTimeout = std::chrono::milliseconds(150);
    config.resultRetryInterval = std::chrono::milliseconds(150);
    config.commandTimeout = std::chrono::milliseconds(2000);
    config.motionTimeout = std::chrono::milliseconds(2000);
    config.authenticationTimeout = std::chrono::milliseconds(500);
    config.maximumSendAttempts = 2;
    config.maximumPendingCommands = 1;
    config.preSharedKeyHex = kTestPsk;
    config.logFilePath = "Robot_Control.test.log";
    config.maximumLogBytes = 1024;
    config.retainedLogFiles = 2;

    std::filesystem::remove(config.logFilePath);
    std::filesystem::remove(config.logFilePath + ".1");
    std::filesystem::remove(config.logFilePath + ".2");
    std::filesystem::remove("Robot_Control.duplicate.test.log");

    std::string knownProof;
    check(robot_control::AuthCrypto::buildProof(
              kTestPsk,
              "server",
              kClientNonce,
              "ffeeddccbbaa99887766554433221100",
              knownProof) &&
              knownProof ==
                  "b9cab1e1efa148e346f93d3b267f97e3"
                  "aaf3bad142f938db8376c90c93581f50",
          "HMAC-SHA256 matches independent test vector");

    robot_control::RobotManager manager(config);
    check(manager.start(), "RobotManager starts");
    if (failures != 0) {
        WSACleanup();
        return 1;
    }

    {
        robot_control::RobotManagerConfig duplicateConfig = config;
        duplicateConfig.logFilePath = "Robot_Control.duplicate.test.log";
        robot_control::RobotManager duplicate(duplicateConfig);
        check(!duplicate.start(),
              "second RobotManager cannot share UDP/TCP ports");
    }

    testUdpDiscovery(config.udpPort);

    SOCKET unauthenticated = connectTcp(config.tcpPort);
    check(unauthenticated != INVALID_SOCKET,
          "unauthenticated TCP connection opens");
    check(sendLine(unauthenticated,
                   "{\"type\":\"online\",\"online\":true}"),
          "unauthenticated frame sent");
    std::string line;
    check(!receiveLine(unauthenticated, line),
          "unauthenticated client is disconnected");
    closesocket(unauthenticated);

    SOCKET first = connectTcp(config.tcpPort);
    check(first != INVALID_SOCKET, "first ESP32 TCP connection");
    check(authenticate(first), "mutual authentication succeeds");
    check(waitForConnection(manager, true), "authenticated client is online");
    check(sendLine(first,
                   "{\"type\":\"online\",\"online\":true}"),
          "online frame sent");
    check(sendLine(first,
                   "{\"type\":\"status\",\"left\":\"closed\","
                   "\"right\":\"stopped\",\"right_enabled\":false,"
                   "\"motor\":\"stopped\",\"fault\":[]}"),
          "initial stopped status sent");
    check(waitForMotionKnown(manager), "stopped status reconciles motion");

    auto queuedQuery = manager.sendCommandAsync("query_status");
    check(receiveLine(first, line), "queued query command received");
    std::string queuedQueryId;
    std::string command;
    check(parseCommand(line, queuedQueryId, command) &&
              command == "query_status",
          "queued query command parsed");
    auto rejectedQuery = manager.sendCommandAsync("query_status");
    check(rejectedQuery.wait_for(std::chrono::milliseconds(100)) ==
              std::future_status::ready,
          "pending command limit rejects excess command");
    if (rejectedQuery.wait_for(std::chrono::seconds(0)) ==
        std::future_status::ready) {
        check(rejectedQuery.get().outcome ==
                  robot_control::CommandOutcome::Failed,
              "pending limit reports failed outcome");
    }

    auto stopFuture = manager.sendCommandAsync("stop");
    check(receiveLine(first, line),
          "safety stop bypasses normal pending limit");
    std::string stopId;
    check(parseCommand(line, stopId, command) && command == "stop",
          "safety stop command parsed");
    auto repeatedStop = manager.sendCommandAsync("stop");
    check(repeatedStop.wait_for(std::chrono::milliseconds(100)) ==
              std::future_status::ready,
          "duplicate pending stop is rejected");
    if (repeatedStop.wait_for(std::chrono::seconds(0)) ==
        std::future_status::ready) {
        check(repeatedStop.get().outcome ==
                  robot_control::CommandOutcome::Failed,
              "duplicate stop reports failed outcome");
    }
    check(sendLine(first,
                   "{\"cmd_id\":\"" + stopId +
                       "\",\"state\":\"stopped\"}"),
          "safety stop completion sent");
    check(stopFuture.wait_for(std::chrono::seconds(1)) ==
              std::future_status::ready,
          "safety stop completes");
    if (stopFuture.wait_for(std::chrono::seconds(0)) ==
        std::future_status::ready) {
        check(stopFuture.get().succeeded(),
              "safety stop completion succeeds");
    }

    check(sendLine(first,
                   "{\"cmd_id\":\"" + queuedQueryId +
                       "\",\"state\":\"closed\"}"),
          "queued query completion sent");
    check(queuedQuery.wait_for(std::chrono::seconds(1)) ==
              std::future_status::ready,
          "queued query completes");
    if (queuedQuery.wait_for(std::chrono::seconds(0)) ==
        std::future_status::ready) {
        check(queuedQuery.get().succeeded(),
              "queued query completion succeeds");
    }

    check(sendLine(first, "{\"type\":\"heartbeat\"}"),
          "heartbeat sent");
    check(receiveLine(first, line) && line == "{\"type\":\"alive\"}",
          "alive reply received");

    auto openFuture = manager.sendCommandAsync("open_left");
    check(receiveLine(first, line), "open command received");
    std::string openId;
    check(parseCommand(line, openId, command) && command == "open_left",
          "open command parsed");
    check(sendLine(first,
                   "{\"cmd_id\":\"" + openId +
                       "\",\"state\":\"opening\"}"),
          "opening state sent");
    check(receiveLine(first, line),
          "accepted motion is retried until final state");
    std::string acceptedRetryId;
    check(parseCommand(line, acceptedRetryId, command) &&
              acceptedRetryId == openId,
          "accepted motion retry uses identical cmd_id");
    check(sendLine(first,
                   "{\"cmd_id\":\"" + openId +
                       "\",\"state\":\"opened\"}"),
          "opened state sent");
    check(openFuture.wait_for(std::chrono::seconds(1)) ==
              std::future_status::ready,
          "open future completed");
    if (openFuture.wait_for(std::chrono::seconds(0)) ==
        std::future_status::ready) {
        const auto result = openFuture.get();
        check(result.succeeded() && result.state == "opened",
              "open command succeeded");
    }

    auto interruptedFuture = manager.sendCommandAsync("open_left");
    check(receiveLine(first, line), "interrupted open command received");
    std::string interruptedId;
    check(parseCommand(line, interruptedId, command) &&
              command == "open_left",
          "interrupted open command parsed");
    check(sendLine(first,
                   "{\"cmd_id\":\"" + interruptedId +
                       "\",\"state\":\"stopped\"}"),
          "interrupted open stopped state sent");
    check(interruptedFuture.wait_for(std::chrono::seconds(1)) ==
              std::future_status::ready,
          "interrupted open future completed");
    if (interruptedFuture.wait_for(std::chrono::seconds(0)) ==
        std::future_status::ready) {
        const auto result = interruptedFuture.get();
        check(!result.succeeded() &&
                  result.outcome == robot_control::CommandOutcome::Failed,
              "stopped open command is not reported as success");
    }
    check(sendLine(first,
                   "{\"type\":\"status\",\"left\":\"opened\","
                   "\"right\":\"stopped\",\"right_enabled\":false,"
                   "\"motor\":\"stopped\",\"fault\":[]}"),
          "post-interruption stopped status sent");
    check(waitForMotionKnown(manager),
          "post-interruption status reconciles motion");

    auto closeFuture = manager.sendCommandAsync("close_left");
    check(receiveLine(first, line), "close command received");
    std::string closeId;
    check(parseCommand(line, closeId, command) && command == "close_left",
          "close command parsed");
    closesocket(first);

    SOCKET second = connectTcp(config.tcpPort);
    check(second != INVALID_SOCKET, "ESP32 reconnects");
    check(authenticate(second), "reconnected ESP32 authenticates");
    check(receiveLine(second, line), "pending command replayed");
    std::string replayId;
    check(parseCommand(line, replayId, command) && replayId == closeId &&
              command == "close_left",
          "replay uses identical cmd_id");
    check(sendLine(second,
                   "{\"cmd_id\":\"" + closeId +
                       "\",\"state\":\"closed\"}"),
          "closed state sent");
    check(closeFuture.wait_for(std::chrono::seconds(1)) ==
              std::future_status::ready,
          "replayed command future completed");
    if (closeFuture.wait_for(std::chrono::seconds(0)) ==
        std::future_status::ready) {
        check(closeFuture.get().succeeded(), "replayed command succeeded");
    }

    auto movingQueryFuture = manager.sendCommandAsync("query_status");
    check(receiveLine(second, line), "moving query command received");
    std::string movingQueryId;
    check(parseCommand(line, movingQueryId, command) &&
              command == "query_status",
          "moving query command parsed");
    check(sendLine(second,
                   "{\"cmd_id\":\"" + movingQueryId +
                       "\",\"state\":\"opening\"}"),
          "moving query state sent");
    check(movingQueryFuture.wait_for(std::chrono::seconds(1)) ==
              std::future_status::ready,
          "moving query completes without retry loop");
    if (movingQueryFuture.wait_for(std::chrono::seconds(0)) ==
        std::future_status::ready) {
        const auto result = movingQueryFuture.get();
        check(result.succeeded() && result.state == "opening",
              "moving query reports current state successfully");
    }

    auto timeoutFuture = manager.sendCommandAsync("query_status");
    std::string firstAttempt;
    std::string secondAttempt;
    check(receiveLine(second, firstAttempt), "query first attempt received");
    check(receiveLine(second, secondAttempt), "query retry received");
    std::string firstId;
    std::string secondId;
    check(parseCommand(firstAttempt, firstId, command) &&
              parseCommand(secondAttempt, secondId, command) &&
              firstId == secondId,
          "retry uses identical cmd_id");
    check(timeoutFuture.wait_for(std::chrono::seconds(1)) ==
              std::future_status::ready,
          "unacknowledged command times out");
    if (timeoutFuture.wait_for(std::chrono::seconds(0)) ==
        std::future_status::ready) {
        check(timeoutFuture.get().outcome ==
                  robot_control::CommandOutcome::TimedOut,
              "timeout outcome reported");
    }

    closesocket(second);
    manager.stop();
    check(std::filesystem::exists(config.logFilePath + ".1"),
          "log rotation keeps a backup file");
    WSACleanup();

    if (failures != 0) {
        std::cerr << failures << " RobotManager test(s) failed\n";
        return 1;
    }
    std::cout << "All RobotManager integration tests passed\n";
    return 0;
}
