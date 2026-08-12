#include "json_protocol.h"

#include <iostream>
#include <string>

namespace {

int failures = 0;

void check(bool condition, const std::string &name)
{
    if (!condition) {
        std::cerr << "FAILED: " << name << "\n";
        ++failures;
    }
}

void testExactEncoding()
{
    check(robot_control::JsonProtocol::buildDiscoveryReply(8888) ==
              "{\"type\":\"robot_master\",\"tcp_port\":8888}",
          "discovery reply is exact");
    check(robot_control::JsonProtocol::buildCommand("1001", "open_left") ==
              "{\"cmd_id\":\"1001\",\"command\":\"open_left\"}",
          "command is exact");
    check(robot_control::JsonProtocol::buildAlive() ==
              "{\"type\":\"alive\"}",
          "alive is exact");
    check(robot_control::JsonProtocol::buildAuthChallenge(
              "00112233445566778899aabbccddeeff",
              "ffeeddccbbaa99887766554433221100",
              std::string(64, 'a')) ==
              "{\"type\":\"auth_challenge\","
              "\"client_nonce\":\"00112233445566778899aabbccddeeff\","
              "\"server_nonce\":\"ffeeddccbbaa99887766554433221100\","
              "\"server_proof\":\"" + std::string(64, 'a') + "\"}",
          "auth challenge is exact");
    check(robot_control::JsonProtocol::buildAuthOk() ==
              "{\"type\":\"auth_ok\"}",
          "auth ok is exact");
}

void testControlFrames()
{
    robot_control::IncomingMessage message;
    std::string error;

    check(robot_control::JsonProtocol::parseIncoming(
              "{\"cmd_id\":\"1001\",\"command\":\"open_left\"}",
              message,
              error),
          "command parses: " + error);
    check(message.type == robot_control::IncomingType::Command,
          "command type");
    check(message.cmdId == "1001" && message.command == "open_left",
          "command fields");

    check(robot_control::JsonProtocol::parseIncoming(
              "{\"cmd_id\":\"1001\",\"state\":\"opened\"}",
              message,
              error),
          "state parses: " + error);
    check(message.type == robot_control::IncomingType::State,
          "state type");
    check(message.cmdId == "1001" && message.state == "opened",
          "state fields");

    check(robot_control::JsonProtocol::parseIncoming(
              "{\"type\":\"heartbeat\"}", message, error),
          "heartbeat parses");
    check(message.type == robot_control::IncomingType::Heartbeat,
          "heartbeat type");

    check(robot_control::JsonProtocol::parseIncoming(
              "{\"type\":\"alive\"}", message, error),
          "alive parses");
    check(message.type == robot_control::IncomingType::Alive, "alive type");
}

void testStatusAndAuthenticationFrames()
{
    robot_control::IncomingMessage message;
    std::string error;
    check(robot_control::JsonProtocol::parseIncoming(
              "{\"type\":\"status\",\"left\":\"closed\","
              "\"right\":\"stopped\",\"right_enabled\":false,"
              "\"motor\":\"stopped\",\"fault\":[]}",
              message,
              error),
          "status parses: " + error);
    check(message.type == robot_control::IncomingType::Status,
          "status type");
    check(message.left == "closed" && message.right == "stopped" &&
              message.motor == "stopped",
          "status fields");
    check(message.hasRightEnabled && !message.rightEnabled,
          "right capability field");

    check(robot_control::JsonProtocol::parseIncoming(
              "{\"type\":\"auth_hello\","
              "\"client_nonce\":\"00112233445566778899aabbccddeeff\"}",
              message,
              error),
          "auth hello parses: " + error);
    check(message.type == robot_control::IncomingType::AuthHello,
          "auth hello type");

    check(robot_control::JsonProtocol::parseIncoming(
              "{\"type\":\"auth_response\",\"client_proof\":\"" +
                  std::string(64, 'b') + "\"}",
              message,
              error),
          "auth response parses: " + error);
    check(message.type == robot_control::IncomingType::AuthResponse,
          "auth response type");
}

void testInvalidFrames()
{
    robot_control::IncomingMessage message;
    std::string error;
    check(!robot_control::JsonProtocol::parseIncoming(
              "{\"type\":\"status\"} trailing", message, error),
          "trailing data rejected");
    check(!robot_control::JsonProtocol::parseIncoming(
              "{\"type\":\"status\",\"type\":\"fault\"}",
              message,
              error),
          "duplicate field rejected");
    check(!robot_control::JsonProtocol::parseIncoming(
              "{\"state\":\"opened\"}", message, error),
          "state without cmd_id rejected");
    check(!robot_control::JsonProtocol::parseIncoming(
              "{\"type\":\"auth_hello\"}", message, error),
          "incomplete auth hello rejected");
    check(!robot_control::JsonProtocol::parseIncoming(
              "{\"type\":\"reply\",\"cmd_id\":\"1\","
              "\"state\":\"opened\"}",
              message,
              error),
          "unknown explicit message type rejected");
    check(!robot_control::JsonProtocol::parseIncoming(
              "{}", message, error),
          "empty object rejected");
}

}  // namespace

int main()
{
    testExactEncoding();
    testControlFrames();
    testStatusAndAuthenticationFrames();
    testInvalidFrames();

    if (failures != 0) {
        std::cerr << failures << " protocol test(s) failed\n";
        return 1;
    }
    std::cout << "All JSON protocol tests passed\n";
    return 0;
}
