#include "robot_manager.h"

#include <atomic>
#include <chrono>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include <winsock2.h>
#include <windows.h>

namespace {

std::atomic_bool keepRunning{true};

BOOL WINAPI consoleControlHandler(DWORD signal)
{
    if (signal == CTRL_C_EVENT || signal == CTRL_BREAK_EVENT ||
        signal == CTRL_CLOSE_EVENT || signal == CTRL_SHUTDOWN_EVENT) {
        keepRunning = false;
        return TRUE;
    }
    return FALSE;
}

bool parsePort(const std::string &text, std::uint16_t &port)
{
    try {
        std::size_t parsed = 0;
        unsigned long value = std::stoul(text, &parsed);
        if (parsed != text.size() || value == 0 || value > 65535) {
            return false;
        }
        port = static_cast<std::uint16_t>(value);
        return true;
    } catch (...) {
        return false;
    }
}

void printUsage(const char *program)
{
    std::cout << "Usage: " << program
              << " [--udp 5000] [--tcp 8888] [--headless]\n"
              << "Required environment: ROBOT_CONTROL_PSK=<64 hex chars>\n";
}

enum class ParseResult {
    Ok,
    Help,
    Error,
};

ParseResult parseArguments(int argc,
                           char **argv,
                           robot_control::RobotManagerConfig &config,
                           bool &headless)
{
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if ((arg == "--help") || (arg == "-h")) {
            printUsage(argv[0]);
            return ParseResult::Help;
        }
        if (arg == "--udp" && i + 1 < argc) {
            if (!parsePort(argv[++i], config.udpPort)) {
                std::cerr << "Invalid UDP port\n";
                return ParseResult::Error;
            }
            continue;
        }
        if (arg == "--tcp" && i + 1 < argc) {
            if (!parsePort(argv[++i], config.tcpPort)) {
                std::cerr << "Invalid TCP port\n";
                return ParseResult::Error;
            }
            continue;
        }
        if (arg == "--headless") {
            headless = true;
            continue;
        }

        std::cerr << "Unknown argument: " << arg << "\n";
        printUsage(argv[0]);
        return ParseResult::Error;
    }
    return ParseResult::Ok;
}

std::string trim(std::string value)
{
    while (!value.empty() &&
           std::isspace(static_cast<unsigned char>(value.back())) != 0) {
        value.pop_back();
    }
    std::size_t start = 0;
    while (start < value.size() &&
           std::isspace(static_cast<unsigned char>(value[start])) != 0) {
        ++start;
    }
    return value.substr(start);
}

std::string lower(std::string value)
{
    for (char &c : value) {
        c = static_cast<char>(
            std::tolower(static_cast<unsigned char>(c)));
    }
    return value;
}

void printLast(const robot_control::IncomingMessage &message)
{
    if (message.rawJson.empty()) {
        std::cout << "No ESP32 message received yet.\n";
        return;
    }

    std::cout << "Last ESP32 message:\n"
              << "  type:   " << (message.rawType.empty() ? "-" : message.rawType) << "\n"
              << "  cmd_id: " << (message.cmdId.empty() ? "-" : message.cmdId) << "\n"
              << "  state:  " << (message.state.empty() ? "-" : message.state) << "\n"
              << "  left:   " << (message.left.empty() ? "-" : message.left) << "\n"
              << "  right:  " << (message.right.empty() ? "-" : message.right) << "\n"
              << "  motor:  " << (message.motor.empty() ? "-" : message.motor) << "\n"
              << "  right enabled: "
              << (message.hasRightEnabled
                      ? (message.rightEnabled ? "yes" : "no")
                      : "-")
              << "\n"
              << "  fault:  " << message.faults << "\n"
              << "  raw:    " << message.rawJson << "\n";
}

bool handleConsoleCommand(robot_control::RobotManager &manager,
                          const std::string &command)
{
    if (command == "open_left" || command == "lo" || command == "ol" ||
        command == "open") {
        manager.openLeft();
        return true;
    }
    if (command == "close_left" || command == "lc" || command == "cl" ||
        command == "close") {
        manager.closeLeft();
        return true;
    }
    if (command == "open_right" || command == "ro" || command == "or") {
        manager.openRight();
        return true;
    }
    if (command == "close_right" || command == "rc" || command == "cr") {
        manager.closeRight();
        return true;
    }
    if (command == "open_all" || command == "oa" || command == "all_open") {
        manager.openAll();
        return true;
    }
    if (command == "close_all" || command == "ca" || command == "all_close") {
        manager.closeAll();
        return true;
    }
    if (command == "stop" || command == "s") {
        manager.stopDoor();
        return true;
    }
    if (command == "status" || command == "st" || command == "query_status") {
        manager.queryStatus();
        return true;
    }
    if (command == "reset" || command == "reset_fault") {
        manager.resetFaults();
        return true;
    }
    if (command == "clients") {
        manager.printClients();
        return true;
    }
    if (command == "last") {
        printLast(manager.lastMessage());
        return true;
    }
    if (command == "pending") {
        manager.printPending();
        return true;
    }
    if (command == "help") {
        manager.printHelp();
        return true;
    }
    return false;
}

}  // namespace

int main(int argc, char **argv)
{
    robot_control::RobotManagerConfig config;
    const char *psk = std::getenv("ROBOT_CONTROL_PSK");
    if (psk != nullptr) {
        config.preSharedKeyHex = psk;
    }
    bool headless = false;
    ParseResult parseResult = parseArguments(argc, argv, config, headless);
    if (parseResult == ParseResult::Help) {
        return 0;
    }
    if (parseResult == ParseResult::Error) {
        return 1;
    }

    WSADATA wsaData{};
    int wsaResult = WSAStartup(MAKEWORD(2, 2), &wsaData);
    if (wsaResult != 0) {
        std::cerr << "WSAStartup failed: " << wsaResult << "\n";
        return 1;
    }

    robot_control::RobotManager manager(config);
    if (!manager.start()) {
        WSACleanup();
        return 1;
    }

    manager.printHelp();
    std::cout << "Waiting for ESP32 discovery and TCP connection...\n";

    if (headless) {
        SetConsoleCtrlHandler(consoleControlHandler, TRUE);
        std::cout << "Headless mode active; use Ctrl+C to stop.\n";
        while (keepRunning) {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
        }
    }

    while (!headless) {
        std::string line;
        std::cout << "Robot_Control> ";
        if (!std::getline(std::cin, line)) {
            break;
        }

        std::string input = trim(line);
        std::string command = lower(input);
        if (command.empty()) {
            continue;
        }
        if (command == "quit" || command == "exit") {
            break;
        }

        if (!handleConsoleCommand(manager, command)) {
            std::cout << "Unknown command: " << command << "\n";
            manager.printHelp();
        }
    }

    manager.stop();
    if (headless) {
        SetConsoleCtrlHandler(consoleControlHandler, FALSE);
    }
    WSACleanup();
    return 0;
}
