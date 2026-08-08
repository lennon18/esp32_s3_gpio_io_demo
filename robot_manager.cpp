#include "robot_manager.h"

#include <chrono>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace robot_control {
namespace {

std::string nowText()
{
    auto now = std::chrono::system_clock::now();
    std::time_t t = std::chrono::system_clock::to_time_t(now);
    std::tm local{};
#ifdef _WIN32
    localtime_s(&local, &t);
#else
    localtime_r(&t, &local);
#endif
    std::ostringstream out;
    out << std::put_time(&local, "%H:%M:%S");
    return out.str();
}

std::string incomingTypeName(IncomingType type)
{
    switch (type) {
    case IncomingType::State:
        return "state";
    case IncomingType::Status:
        return "status";
    case IncomingType::Fault:
        return "fault";
    case IncomingType::Heartbeat:
        return "heartbeat";
    case IncomingType::HeartbeatAck:
        return "heartbeat_ack";
    case IncomingType::Unknown:
    default:
        return "unknown";
    }
}

}  // namespace

RobotManager::RobotManager(RobotManagerConfig config)
    : config_(config)
{
    auto now = std::chrono::system_clock::now();
    auto seconds = std::chrono::duration_cast<std::chrono::seconds>(
                       now.time_since_epoch())
                       .count();
    commandSessionPrefix_ = "r" + std::to_string(seconds);

    udpServer_.setLogCallback(
        [this](const std::string &message) { log(message); });

    tcpServer_.setLogCallback(
        [this](const std::string &message) { log(message); });
    tcpServer_.setMessageCallback(
        [this](std::uint64_t clientId, const std::string &line) {
            handleTcpMessage(clientId, line);
        });
    tcpServer_.setClientConnectedCallback(
        [this](std::uint64_t clientId, const std::string &endpoint) {
            handleClientConnected(clientId, endpoint);
        });
    tcpServer_.setClientDisconnectedCallback(
        [this](std::uint64_t clientId, const std::string &endpoint) {
            handleClientDisconnected(clientId, endpoint);
        });
}

RobotManager::~RobotManager()
{
    stop();
}

bool RobotManager::start()
{
    if (running_) {
        return true;
    }

    if (!tcpServer_.start(config_.tcpPort)) {
        return false;
    }
    if (!udpServer_.start(config_.udpPort, config_.tcpPort)) {
        tcpServer_.stop();
        return false;
    }

    running_ = true;
    log("Robot_Control started: UDP " + std::to_string(config_.udpPort) +
        ", TCP " + std::to_string(config_.tcpPort));
    return true;
}

void RobotManager::stop()
{
    if (!running_.exchange(false)) {
        return;
    }
    udpServer_.stop();
    tcpServer_.stop();
    log("Robot_Control stopped");
}

bool RobotManager::openLeft()
{
    return sendCommand("open_left");
}

bool RobotManager::closeLeft()
{
    return sendCommand("close_left");
}

bool RobotManager::openRight()
{
    return sendCommand("open_right");
}

bool RobotManager::closeRight()
{
    return sendCommand("close_right");
}

bool RobotManager::stopDoor()
{
    return sendCommand("stop");
}

bool RobotManager::queryStatus()
{
    return sendCommand("query_status");
}

bool RobotManager::sendCommand(const std::string &command)
{
    if (!tcpServer_.hasClient()) {
        log("No ESP32 client is connected; command not sent: " + command);
        return false;
    }

    std::string cmdId = nextCmdId();
    std::string json = JsonProtocol::buildCommand(cmdId, command);
    bool ok = tcpServer_.sendLineToActiveClient(json);
    if (ok) {
        log("PC -> " + json);
    } else {
        log("Command send failed: " + command);
    }
    return ok;
}

bool RobotManager::isConnected() const
{
    return tcpServer_.hasClient();
}

IncomingMessage RobotManager::lastMessage() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return lastMessage_;
}

void RobotManager::printClients() const
{
    auto clients = tcpServer_.clients();
    if (clients.empty()) {
        std::cout << "No ESP32 clients connected.\n";
        return;
    }

    std::cout << "Connected ESP32 clients:\n";
    for (const auto &client : clients) {
        std::cout << "  id=" << client.id
                  << " endpoint=" << client.endpoint << "\n";
    }
}

void RobotManager::printHelp() const
{
    std::cout << "\nCommands:\n"
              << "  open_left, ol, open      send open_left\n"
              << "  close_left, cl, close    send close_left\n"
              << "  open_right, or           send open_right\n"
              << "  close_right, cr          send close_right\n"
              << "  stop, s                  send stop\n"
              << "  status, st               send query_status\n"
              << "  clients                  list connected ESP32 clients\n"
              << "  last                     print last received JSON state\n"
              << "  help                     show this help\n"
              << "  quit                     exit\n\n";
}

void RobotManager::handleTcpMessage(std::uint64_t clientId,
                                    const std::string &line)
{
    IncomingMessage message;
    std::string error;
    if (!JsonProtocol::parseIncoming(line, message, error)) {
        log("ESP32[" + std::to_string(clientId) +
            "] invalid JSON: " + error + " raw=" + line);
        return;
    }

    if (message.type == IncomingType::Heartbeat) {
        tcpServer_.sendLine(clientId, JsonProtocol::buildHeartbeatAck());
        log("ESP32[" + std::to_string(clientId) +
            "] heartbeat received; heartbeat_ack sent");
        return;
    }

    updateLastMessage(message);

    std::ostringstream out;
    out << "ESP32[" << clientId << "] "
        << incomingTypeName(message.type)
        << " cmd_id=" << (message.cmdId.empty() ? "-" : message.cmdId)
        << " state=" << (message.state.empty() ? "-" : message.state)
        << " motor=" << (message.motor.empty() ? "-" : message.motor)
        << " fault=" << message.fault
        << " raw=" << line;
    log(out.str());
}

void RobotManager::handleClientConnected(std::uint64_t clientId,
                                         const std::string &endpoint)
{
    log("Client online: id=" + std::to_string(clientId) +
        " endpoint=" + endpoint);
}

void RobotManager::handleClientDisconnected(std::uint64_t clientId,
                                            const std::string &endpoint)
{
    log("Client offline: id=" + std::to_string(clientId) +
        " endpoint=" + endpoint);
}

void RobotManager::updateLastMessage(const IncomingMessage &message)
{
    std::lock_guard<std::mutex> lock(mutex_);
    lastMessage_ = message;
}

std::string RobotManager::nextCmdId()
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::ostringstream out;
    out << commandSessionPrefix_ << "-"
        << std::setw(3) << std::setfill('0') << commandSequence_++;
    return out.str();
}

void RobotManager::log(const std::string &message) const
{
    std::cout << "[" << nowText() << "] " << message << std::endl;
}

}  // namespace robot_control
