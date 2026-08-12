#include "robot_manager.h"

#include "auth_crypto.h"

#include <algorithm>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <utility>
#include <vector>

namespace robot_control {
namespace {

std::string nowText()
{
    const auto now = std::chrono::system_clock::now();
    const std::time_t value = std::chrono::system_clock::to_time_t(now);
    std::tm local{};
    localtime_s(&local, &value);
    std::ostringstream out;
    out << std::put_time(&local, "%Y-%m-%d %H:%M:%S");
    return out.str();
}

const char *incomingTypeName(IncomingType type)
{
    switch (type) {
    case IncomingType::Online:
        return "online";
    case IncomingType::Command:
        return "command";
    case IncomingType::State:
        return "state";
    case IncomingType::Status:
        return "status";
    case IncomingType::Fault:
        return "fault";
    case IncomingType::Heartbeat:
        return "heartbeat";
    case IncomingType::Alive:
        return "alive";
    case IncomingType::AuthHello:
        return "auth_hello";
    case IncomingType::AuthChallenge:
        return "auth_challenge";
    case IncomingType::AuthResponse:
        return "auth_response";
    case IncomingType::AuthOk:
        return "auth_ok";
    case IncomingType::Unknown:
    default:
        return "unknown";
    }
}

std::string toBase36(std::uint64_t value)
{
    static constexpr char digits[] = "0123456789abcdefghijklmnopqrstuvwxyz";
    std::string result;
    do {
        result.push_back(digits[value % 36U]);
        value /= 36U;
    } while (value != 0U);
    std::reverse(result.begin(), result.end());
    return result;
}

bool isSupportedCommand(const std::string &command)
{
    return command == "open_left" || command == "close_left" ||
           command == "open_right" || command == "close_right" ||
           command == "open_all" || command == "close_all" ||
           command == "stop" || command == "query_status" ||
           command == "reset_fault";
}

bool isMotionCommand(const std::string &command)
{
    return command == "open_left" || command == "close_left" ||
           command == "open_right" || command == "close_right" ||
           command == "open_all" || command == "close_all";
}

bool isOpenCommand(const std::string &command)
{
    return command == "open_left" || command == "open_right" ||
           command == "open_all";
}

bool isCloseCommand(const std::string &command)
{
    return command == "close_left" || command == "close_right" ||
           command == "close_all";
}

bool isKnownState(const std::string &state)
{
    return state == "opening" || state == "closing" ||
           state == "opened" || state == "closed" ||
           state == "stopped" || state == "fault";
}

enum class CommandStateDisposition {
    Accepted,
    Completed,
    Failed,
};

CommandStateDisposition classifyCommandState(const std::string &command,
                                              const std::string &state)
{
    if (isOpenCommand(command)) {
        if (state == "opening") {
            return CommandStateDisposition::Accepted;
        }
        return state == "opened" ? CommandStateDisposition::Completed
                                  : CommandStateDisposition::Failed;
    }
    if (isCloseCommand(command)) {
        if (state == "closing") {
            return CommandStateDisposition::Accepted;
        }
        return state == "closed" ? CommandStateDisposition::Completed
                                  : CommandStateDisposition::Failed;
    }
    if (command == "stop") {
        return state == "stopped" ? CommandStateDisposition::Completed
                                   : CommandStateDisposition::Failed;
    }
    if (command == "query_status") {
        return state == "fault" ? CommandStateDisposition::Failed
                                 : CommandStateDisposition::Completed;
    }
    if (command == "reset_fault") {
        const bool stoppedState = state == "opened" || state == "closed" ||
                                  state == "stopped";
        return stoppedState ? CommandStateDisposition::Completed
                            : CommandStateDisposition::Failed;
    }

    return CommandStateDisposition::Failed;
}

void completePromise(
    const std::shared_ptr<std::promise<CommandResult>> &promise,
    CommandResult result)
{
    if (promise != nullptr) {
        promise->set_value(std::move(result));
    }
}

}  // namespace

RobotManager::RobotManager(RobotManagerConfig config)
    : config_(std::move(config))
{
    const auto now = std::chrono::high_resolution_clock::now();
    commandSessionPrefix_ =
        "r" + toBase36(static_cast<std::uint64_t>(
                  now.time_since_epoch().count()));
    std::error_code error;
    if (std::filesystem::exists(config_.logFilePath, error)) {
        logBytes_ = std::filesystem::file_size(config_.logFilePath, error);
        if (error) {
            logBytes_ = 0;
        }
    }
    logFile_.open(config_.logFilePath, std::ios::app);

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
    if (!AuthCrypto::validKey(config_.preSharedKeyHex)) {
        log("ROBOT_CONTROL_PSK must contain exactly 64 hexadecimal characters");
        return false;
    }
    if (config_.maximumSendAttempts == 0U ||
        config_.maximumPendingCommands == 0U) {
        log("Command retry and pending limits must be greater than zero");
        return false;
    }
    if (!tcpServer_.start(config_.tcpPort)) {
        return false;
    }
    if (!udpServer_.start(config_.udpPort, config_.tcpPort)) {
        tcpServer_.stop();
        return false;
    }

    running_ = true;
    monitorThread_ = std::thread(&RobotManager::monitorPendingCommands, this);
    log("Robot_Control started: UDP " + std::to_string(config_.udpPort) +
        ", TCP " + std::to_string(config_.tcpPort) +
        ", authenticated single-ESP mode");
    return true;
}

void RobotManager::stop()
{
    if (!running_.exchange(false)) {
        return;
    }
    monitorWake_.notify_all();
    udpServer_.stop();
    tcpServer_.stop();
    if (monitorThread_.joinable()) {
        monitorThread_.join();
    }

    std::vector<std::pair<std::shared_ptr<std::promise<CommandResult>>,
                          CommandResult>> completions;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto &entry : pendingCommands_) {
            completions.push_back(
                {entry.second.promise,
                 CommandResult{entry.first,
                               entry.second.command,
                               "fault",
                               CommandOutcome::ManagerStopped}});
        }
        pendingCommands_.clear();
        authenticationSessions_.clear();
        activeClientId_ = 0;
        activeEndpoint_.clear();
        activeMotionCmdId_.clear();
        motionUncertain_ = true;
    }
    for (auto &completion : completions) {
        completePromise(completion.first, std::move(completion.second));
    }
    log("Robot_Control stopped");
}

bool RobotManager::openLeft() { return sendCommand("open_left"); }
bool RobotManager::closeLeft() { return sendCommand("close_left"); }
bool RobotManager::openRight() { return sendCommand("open_right"); }
bool RobotManager::closeRight() { return sendCommand("close_right"); }
bool RobotManager::openAll() { return sendCommand("open_all"); }
bool RobotManager::closeAll() { return sendCommand("close_all"); }
bool RobotManager::stopDoor() { return sendCommand("stop"); }
bool RobotManager::queryStatus() { return sendCommand("query_status"); }
bool RobotManager::resetFaults() { return sendCommand("reset_fault"); }

bool RobotManager::sendCommand(const std::string &command)
{
    return enqueueCommand(command, nullptr);
}

std::future<CommandResult> RobotManager::sendCommandAsync(
    const std::string &command)
{
    auto promise = std::make_shared<std::promise<CommandResult>>();
    std::future<CommandResult> future = promise->get_future();
    enqueueCommand(command, promise);
    return future;
}

bool RobotManager::enqueueCommand(
    const std::string &command,
    const std::shared_ptr<std::promise<CommandResult>> &promise)
{
    if (!isSupportedCommand(command)) {
        log("Unsupported command rejected locally: " + command);
        completePromise(promise,
                        CommandResult{"", command, "fault",
                                      CommandOutcome::InvalidCommand});
        return false;
    }

    const bool motion = isMotionCommand(command);
    std::string cmdId;
    std::string json;
    std::uint64_t clientId = 0;
    const auto now = std::chrono::steady_clock::now();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (activeClientId_ == 0) {
            log("No authenticated ESP32 is connected; command not sent: " +
                command);
            completePromise(promise,
                            CommandResult{"", command, "fault",
                                          CommandOutcome::NotConnected});
            return false;
        }
        if (motion && motionUncertain_) {
            log("Motion command blocked until ESP32 reports motor=stopped");
            completePromise(promise,
                            CommandResult{"", command, "fault",
                                          CommandOutcome::Failed});
            return false;
        }
        if (motion && !activeMotionCmdId_.empty()) {
            log("Motion command blocked while another motion is pending");
            completePromise(promise,
                            CommandResult{"", command, "fault",
                                          CommandOutcome::Failed});
            return false;
        }
        const bool stopAlreadyPending =
            command == "stop" &&
            std::any_of(pendingCommands_.begin(),
                        pendingCommands_.end(),
                        [](const auto &entry) {
                            return entry.second.command == "stop";
                        });
        if (stopAlreadyPending ||
            (command != "stop" &&
             pendingCommands_.size() >= config_.maximumPendingCommands)) {
            log("Pending command limit reached; command rejected: " +
                command);
            completePromise(promise,
                            CommandResult{"", command, "fault",
                                          CommandOutcome::Failed});
            return false;
        }

        clientId = activeClientId_;
        cmdId = nextCmdIdLocked();
        json = JsonProtocol::buildCommand(cmdId, command);
        PendingCommand pending;
        pending.clientId = clientId;
        pending.command = command;
        pending.json = json;
        pending.firstSent = now;
        pending.lastSent = now;
        pending.deadline = now +
                           (motion ? config_.motionTimeout
                                   : config_.commandTimeout);
        pending.sendAttempts = 1U;
        pending.promise = promise;
        pendingCommands_.emplace(cmdId, std::move(pending));
        if (motion) {
            activeMotionCmdId_ = cmdId;
        }
    }

    const bool sent = tcpServer_.sendLine(clientId, json);
    if (sent) {
        log("PC -> ESP32[" + std::to_string(clientId) + "] " + json);
    } else {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto pending = pendingCommands_.find(cmdId);
        if (pending != pendingCommands_.end()) {
            pending->second.needsReplay = true;
            pending->second.clientId = 0;
        }
        log("Initial send failed; command retained for same-id reconnect: " +
            cmdId);
    }
    monitorWake_.notify_all();
    return true;
}

bool RobotManager::isConnected() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return activeClientId_ != 0;
}

IncomingMessage RobotManager::lastMessage() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return lastMessage_;
}

ConnectionSnapshot RobotManager::connection() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return ConnectionSnapshot{activeClientId_,
                              activeEndpoint_,
                              !authenticationSessions_.empty() ||
                                  activeClientId_ != 0,
                              activeClientId_ != 0,
                              motionUncertain_,
                              lastMessage_};
}

void RobotManager::printClients() const
{
    const ConnectionSnapshot snapshot = connection();
    if (!snapshot.socketConnected) {
        std::cout << "No ESP32 socket is connected.\n";
        return;
    }
    std::cout << "ESP32 connection: client=" << snapshot.clientId
              << " endpoint=" << snapshot.endpoint
              << " authenticated="
              << (snapshot.authenticated ? "yes" : "no")
              << " motion_uncertain="
              << (snapshot.motionUncertain ? "yes" : "no") << "\n";
}

void RobotManager::printPending() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (pendingCommands_.empty()) {
        std::cout << "No commands are waiting for ESP32 replies.\n";
        return;
    }
    const auto now = std::chrono::steady_clock::now();
    std::cout << "Pending commands:\n";
    for (const auto &entry : pendingCommands_) {
        const auto age = std::chrono::duration_cast<std::chrono::seconds>(
                             now - entry.second.firstSent)
                             .count();
        std::cout << "  cmd_id=" << entry.first
                  << " command=" << entry.second.command
                  << " state="
                  << (entry.second.accepted ? "accepted" : "sent")
                  << " attempts=" << entry.second.sendAttempts
                  << " age=" << age << "s\n";
    }
}

void RobotManager::printHelp() const
{
    std::cout << "\nCommands:\n"
              << "  open_left, lo, open      send open_left\n"
              << "  close_left, lc, close    send close_left\n"
              << "  open_right, ro           send open_right\n"
              << "  close_right, rc          send close_right\n"
              << "  open_all, oa             send open_all\n"
              << "  close_all, ca            send close_all\n"
              << "  stop, s                  send stop\n"
              << "  status, st               send query_status\n"
              << "  reset                    send reset_fault\n"
              << "  clients                  show ESP32 connection\n"
              << "  pending                  list commands awaiting replies\n"
              << "  last                     print last received state\n"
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
            "] invalid JSON: " + error);
        tcpServer_.disconnectClient(clientId);
        return;
    }

    if (message.type == IncomingType::AuthHello) {
        handleAuthHello(clientId, message);
        return;
    }
    if (message.type == IncomingType::AuthResponse) {
        handleAuthResponse(clientId, message);
        return;
    }

    bool authenticated = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        authenticated = clientId == activeClientId_;
    }
    if (!authenticated) {
        log("Unauthenticated ESP32 frame rejected");
        tcpServer_.disconnectClient(clientId);
        return;
    }
    handleAuthenticatedMessage(clientId, message);
}

void RobotManager::handleClientConnected(std::uint64_t clientId,
                                         const std::string &endpoint)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        AuthenticationSession session;
        session.endpoint = endpoint;
        session.deadline = std::chrono::steady_clock::now() +
                           config_.authenticationTimeout;
        authenticationSessions_[clientId] = std::move(session);
    }
    monitorWake_.notify_all();
    log("Client socket online: id=" + std::to_string(clientId) +
        " endpoint=" + endpoint + "; authentication required");
}

void RobotManager::handleClientDisconnected(std::uint64_t clientId,
                                            const std::string &endpoint)
{
    std::size_t retained = 0;
    bool activeDisconnected = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        authenticationSessions_.erase(clientId);
        if (activeClientId_ == clientId) {
            activeDisconnected = true;
            activeClientId_ = 0;
            activeEndpoint_.clear();
            motionUncertain_ = true;
            for (auto &entry : pendingCommands_) {
                entry.second.clientId = 0;
                entry.second.needsReplay = true;
                retained++;
            }
        }
    }
    monitorWake_.notify_all();
    log("Client offline: id=" + std::to_string(clientId) +
        " endpoint=" + endpoint +
        (activeDisconnected ? "; pending retained=" +
                                  std::to_string(retained)
                            : "; unauthenticated session closed"));
}

void RobotManager::handleAuthHello(std::uint64_t clientId,
                                   const IncomingMessage &message)
{
    bool sessionExists = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        sessionExists = authenticationSessions_.count(clientId) != 0U;
    }
    if (!sessionExists) {
        log("Unexpected auth_hello on an established connection");
        tcpServer_.disconnectClient(clientId);
        return;
    }
    if (!AuthCrypto::validNonce(message.clientNonce)) {
        log("ESP32 authentication rejected: invalid client nonce");
        tcpServer_.disconnectClient(clientId);
        return;
    }

    std::string serverNonce;
    std::string proof;
    if (!AuthCrypto::randomNonce(serverNonce) ||
        !AuthCrypto::buildProof(config_.preSharedKeyHex,
                                "server",
                                message.clientNonce,
                                serverNonce,
                                proof)) {
        log("ESP32 authentication failed: cryptographic operation failed");
        tcpServer_.disconnectClient(clientId);
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto session = authenticationSessions_.find(clientId);
        if (session == authenticationSessions_.end()) {
            return;
        }
        session->second.clientNonce = message.clientNonce;
        session->second.serverNonce = serverNonce;
        session->second.challengeSent = true;
        session->second.deadline = std::chrono::steady_clock::now() +
                                   config_.authenticationTimeout;
    }

    const std::string challenge = JsonProtocol::buildAuthChallenge(
        message.clientNonce, serverNonce, proof);
    if (!tcpServer_.sendLine(clientId, challenge)) {
        tcpServer_.disconnectClient(clientId);
    }
}

void RobotManager::handleAuthResponse(std::uint64_t clientId,
                                      const IncomingMessage &message)
{
    AuthenticationSession session;
    bool challengeIssued = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto found = authenticationSessions_.find(clientId);
        if (found != authenticationSessions_.end() &&
            found->second.challengeSent) {
            session = found->second;
            challengeIssued = true;
        }
    }
    if (!challengeIssued) {
        log("ESP32 authentication rejected: challenge was not issued");
        tcpServer_.disconnectClient(clientId);
        return;
    }

    std::string expected;
    if (!AuthCrypto::buildProof(config_.preSharedKeyHex,
                                "client",
                                session.clientNonce,
                                session.serverNonce,
                                expected) ||
        !AuthCrypto::constantTimeEqual(expected, message.clientProof)) {
        log("ESP32 authentication rejected: client proof mismatch");
        tcpServer_.disconnectClient(clientId);
        return;
    }
    if (!tcpServer_.sendLine(clientId, JsonProtocol::buildAuthOk())) {
        tcpServer_.disconnectClient(clientId);
        return;
    }

    std::uint64_t previousClient = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        previousClient = activeClientId_;
        activeClientId_ = clientId;
        activeEndpoint_ = session.endpoint;
        motionUncertain_ = true;
        authenticationSessions_.erase(clientId);
        for (auto &entry : pendingCommands_) {
            entry.second.clientId = clientId;
            entry.second.needsReplay = true;
        }
    }
    monitorWake_.notify_all();
    log("ESP32 authenticated: id=" + std::to_string(clientId) +
        " endpoint=" + session.endpoint);
    if (previousClient != 0 && previousClient != clientId) {
        log("Replacing previous authenticated ESP32 connection");
        tcpServer_.disconnectClient(previousClient);
    }
}

void RobotManager::handleAuthenticatedMessage(
    std::uint64_t clientId,
    const IncomingMessage &message)
{
    if (message.type == IncomingType::Heartbeat) {
        if (!tcpServer_.sendLine(clientId, JsonProtocol::buildAlive())) {
            tcpServer_.disconnectClient(clientId);
        }
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        lastMessage_ = message;
        if ((message.type == IncomingType::Status ||
             message.type == IncomingType::State) &&
            message.motor == "stopped") {
            motionUncertain_ = false;
        }
    }
    monitorWake_.notify_all();
    handleCommandResult(clientId, message);

    std::ostringstream out;
    out << "ESP32[" << clientId << "] " << incomingTypeName(message.type)
        << " cmd_id=" << (message.cmdId.empty() ? "-" : message.cmdId)
        << " state=" << (message.state.empty() ? "-" : message.state)
        << " left=" << (message.left.empty() ? "-" : message.left)
        << " right=" << (message.right.empty() ? "-" : message.right)
        << " motor=" << (message.motor.empty() ? "-" : message.motor)
        << " fault=" << message.faults;
    log(out.str());
}

void RobotManager::handleCommandResult(
    std::uint64_t clientId,
    const IncomingMessage &message)
{
    if (message.type != IncomingType::State || message.cmdId.empty() ||
        !isKnownState(message.state)) {
        return;
    }

    std::shared_ptr<std::promise<CommandResult>> promise;
    CommandResult result;
    std::string command;
    bool final = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto pending = pendingCommands_.find(message.cmdId);
        if (pending == pendingCommands_.end()) {
            return;
        }
        command = pending->second.command;
        const CommandStateDisposition disposition =
            classifyCommandState(command, message.state);
        if (disposition == CommandStateDisposition::Accepted) {
            pending->second.accepted = true;
        } else {
            final = true;
            const bool succeeded =
                disposition == CommandStateDisposition::Completed;
            if (message.state == "fault" ||
                (!succeeded && isMotionCommand(command))) {
                motionUncertain_ = true;
            } else if (message.state == "stopped") {
                motionUncertain_ = false;
            }
            promise = pending->second.promise;
            result = CommandResult{
                message.cmdId,
                command,
                message.state,
                succeeded ? CommandOutcome::Completed
                          : CommandOutcome::Failed};
            if (activeMotionCmdId_ == message.cmdId) {
                activeMotionCmdId_.clear();
            }
            pendingCommands_.erase(pending);
        }
    }

    if (final) {
        completePromise(promise, result);
    }
    log("Command result: client=" + std::to_string(clientId) +
        " cmd_id=" + message.cmdId + " command=" + command +
        " state=" + message.state);
}

void RobotManager::monitorPendingCommands()
{
    struct SendAction {
        std::string cmdId;
        std::uint64_t clientId = 0;
        std::string json;
    };

    while (running_) {
        std::vector<SendAction> sends;
        std::vector<std::uint64_t> expiredAuthenticationClients;
        std::vector<std::pair<std::shared_ptr<std::promise<CommandResult>>,
                              CommandResult>> completions;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            monitorWake_.wait_for(lock, std::chrono::milliseconds(100));
            if (!running_) {
                break;
            }

            const auto now = std::chrono::steady_clock::now();
            for (const auto &entry : authenticationSessions_) {
                if (now >= entry.second.deadline) {
                    expiredAuthenticationClients.push_back(entry.first);
                }
            }

            for (auto it = pendingCommands_.begin();
                 it != pendingCommands_.end();) {
                PendingCommand &pending = it->second;
                bool timedOut = now >= pending.deadline;
                const bool online = activeClientId_ != 0;
                const bool retryDue = !pending.accepted && online &&
                                      now - pending.lastSent >=
                                          config_.acknowledgementTimeout;
                const bool resultRetryDue = pending.accepted && online &&
                                            now - pending.lastSent >=
                                                config_.resultRetryInterval;
                if (!timedOut && retryDue &&
                    pending.sendAttempts >= config_.maximumSendAttempts &&
                    !pending.needsReplay) {
                    timedOut = true;
                }

                if (timedOut) {
                    if (isMotionCommand(pending.command)) {
                        motionUncertain_ = true;
                    }
                    if (activeMotionCmdId_ == it->first) {
                        activeMotionCmdId_.clear();
                    }
                    completions.push_back(
                        {pending.promise,
                         CommandResult{it->first,
                                       pending.command,
                                       "fault",
                                       CommandOutcome::TimedOut}});
                    log("Command timeout: cmd_id=" + it->first +
                        " command=" + pending.command);
                    it = pendingCommands_.erase(it);
                    continue;
                }

                const bool replay = online && pending.needsReplay;
                const bool regularRetry = retryDue &&
                                          pending.sendAttempts <
                                              config_.maximumSendAttempts;
                if (replay || regularRetry || resultRetryDue) {
                    pending.clientId = activeClientId_;
                    pending.needsReplay = false;
                    pending.lastSent = now;
                    pending.sendAttempts++;
                    sends.push_back(
                        SendAction{it->first, pending.clientId, pending.json});
                }
                ++it;
            }
        }

        for (const std::uint64_t clientId : expiredAuthenticationClients) {
            bool stillExpired = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                const auto session = authenticationSessions_.find(clientId);
                stillExpired =
                    session != authenticationSessions_.end() &&
                    std::chrono::steady_clock::now() >=
                        session->second.deadline;
            }
            if (stillExpired) {
                log("ESP32 authentication timeout: id=" +
                    std::to_string(clientId));
                tcpServer_.disconnectClient(clientId);
            }
        }
        for (auto &completion : completions) {
            completePromise(completion.first, std::move(completion.second));
        }
        for (const SendAction &send : sends) {
            if (tcpServer_.sendLine(send.clientId, send.json)) {
                log("PC -> ESP32[" + std::to_string(send.clientId) +
                    "] retry same cmd_id=" + send.cmdId);
            } else {
                std::lock_guard<std::mutex> lock(mutex_);
                const auto pending = pendingCommands_.find(send.cmdId);
                if (pending != pendingCommands_.end()) {
                    pending->second.needsReplay = true;
                    pending->second.clientId = 0;
                }
            }
        }
    }
}

std::string RobotManager::nextCmdIdLocked()
{
    return commandSessionPrefix_ + "-" + toBase36(commandSequence_++);
}

void RobotManager::rotateLogIfNeededLocked(std::size_t incomingBytes) const
{
    if (config_.maximumLogBytes == 0U ||
        (logBytes_ <= config_.maximumLogBytes &&
         incomingBytes <= config_.maximumLogBytes - logBytes_)) {
        return;
    }

    logFile_.close();
    const std::filesystem::path base(config_.logFilePath);
    std::error_code error;
    if (config_.retainedLogFiles == 0U) {
        std::filesystem::remove(base, error);
    } else {
        for (unsigned int index = config_.retainedLogFiles;
             index > 0U;
             --index) {
            const std::filesystem::path destination =
                config_.logFilePath + "." + std::to_string(index);
            const std::filesystem::path source =
                index == 1U
                    ? base
                    : std::filesystem::path(
                          config_.logFilePath + "." +
                          std::to_string(index - 1U));
            error.clear();
            std::filesystem::remove(destination, error);
            error.clear();
            if (std::filesystem::exists(source, error) && !error) {
                std::filesystem::rename(source, destination, error);
            }
        }
    }

    logFile_.open(config_.logFilePath,
                  std::ios::out | std::ios::trunc);
    logBytes_ = 0;
}

void RobotManager::log(const std::string &message) const
{
    std::lock_guard<std::mutex> lock(logMutex_);
    const std::string line = "[" + nowText() + "] " + message;
    std::cout << line << std::endl;
    rotateLogIfNeededLocked(line.size() + 2U);
    if (logFile_.is_open()) {
        logFile_ << line << std::endl;
        logBytes_ += line.size() + 2U;
    }
}

}  // namespace robot_control
