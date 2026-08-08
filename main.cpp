#include "robot_manager.h"

#include <cctype>
#include <cstdint>
#include <iostream>
#include <string>

#include <winsock2.h>

namespace {

bool parsePort(const std::string &text, std::uint16_t &port)
{
    try {
        unsigned long value = std::stoul(text);
        if (value == 0 || value > 65535) {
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
              << " [--udp 5000] [--tcp 8888]\n";
}

enum class ParseResult {
    Ok,
    Help,
    Error,
};

ParseResult parseArguments(int argc,
                           char **argv,
                           robot_control::RobotManagerConfig &config)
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
              << "  cmd_id: " << (message.cmdId.empty() ? "-" : message.cmdId) << "\n"
              << "  state:  " << (message.state.empty() ? "-" : message.state) << "\n"
              << "  motor:  " << (message.motor.empty() ? "-" : message.motor) << "\n"
              << "  fault:  " << message.fault << "\n"
              << "  raw:    " << message.rawJson << "\n";
}

bool handleConsoleCommand(robot_control::RobotManager &manager,
                          const std::string &command)
{
    if (command == "open_left" || command == "ol" || command == "open") {
        manager.openLeft();
        return true;
    }
    if (command == "close_left" || command == "cl" || command == "close") {
        manager.closeLeft();
        return true;
    }
    if (command == "open_right" || command == "or") {
        manager.openRight();
        return true;
    }
    if (command == "close_right" || command == "cr") {
        manager.closeRight();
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
    if (command == "clients") {
        manager.printClients();
        return true;
    }
    if (command == "last") {
        printLast(manager.lastMessage());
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
    ParseResult parseResult = parseArguments(argc, argv, config);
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

    while (true) {
        std::string line;
        std::cout << "Robot_Control> ";
        if (!std::getline(std::cin, line)) {
            break;
        }

        std::string command = lower(trim(line));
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
    WSACleanup();
    return 0;
}
