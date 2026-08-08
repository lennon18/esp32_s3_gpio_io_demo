#include "json_protocol.h"

#include <cctype>
#include <sstream>

namespace robot_control {
namespace {

void skipWs(const std::string &text, std::size_t &pos)
{
    while (pos < text.size() &&
           std::isspace(static_cast<unsigned char>(text[pos])) != 0) {
        ++pos;
    }
}

bool parseStringLiteral(const std::string &text,
                        std::size_t &pos,
                        std::string &value)
{
    value.clear();
    if (pos >= text.size() || text[pos] != '"') {
        return false;
    }
    ++pos;

    while (pos < text.size()) {
        char c = text[pos++];
        if (c == '"') {
            return true;
        }
        if (c != '\\') {
            value.push_back(c);
            continue;
        }
        if (pos >= text.size()) {
            return false;
        }
        char escaped = text[pos++];
        switch (escaped) {
        case '"':
        case '\\':
        case '/':
            value.push_back(escaped);
            break;
        case 'b':
            value.push_back('\b');
            break;
        case 'f':
            value.push_back('\f');
            break;
        case 'n':
            value.push_back('\n');
            break;
        case 'r':
            value.push_back('\r');
            break;
        case 't':
            value.push_back('\t');
            break;
        case 'u':
            if (pos + 4 > text.size()) {
                return false;
            }
            pos += 4;
            value.push_back('?');
            break;
        default:
            return false;
        }
    }
    return false;
}

bool skipJsonValue(const std::string &text, std::size_t &pos)
{
    skipWs(text, pos);
    if (pos >= text.size()) {
        return false;
    }

    if (text[pos] == '"') {
        std::string ignored;
        return parseStringLiteral(text, pos, ignored);
    }

    if (text[pos] == '{' || text[pos] == '[') {
        char open = text[pos];
        char close = open == '{' ? '}' : ']';
        int depth = 1;
        ++pos;
        while (pos < text.size() && depth > 0) {
            if (text[pos] == '"') {
                std::string ignored;
                if (!parseStringLiteral(text, pos, ignored)) {
                    return false;
                }
                continue;
            }
            if (text[pos] == open) {
                ++depth;
            } else if (text[pos] == close) {
                --depth;
            }
            ++pos;
        }
        return depth == 0;
    }

    while (pos < text.size() &&
           text[pos] != ',' &&
           text[pos] != '}' &&
           text[pos] != ']') {
        ++pos;
    }
    return true;
}

bool findFieldStart(const std::string &json,
                    const std::string &field,
                    std::size_t &valuePos)
{
    std::size_t pos = 0;
    skipWs(json, pos);
    if (pos >= json.size() || json[pos] != '{') {
        return false;
    }
    ++pos;

    while (pos < json.size()) {
        skipWs(json, pos);
        if (pos < json.size() && json[pos] == '}') {
            return false;
        }

        std::string key;
        if (!parseStringLiteral(json, pos, key)) {
            return false;
        }
        skipWs(json, pos);
        if (pos >= json.size() || json[pos] != ':') {
            return false;
        }
        ++pos;
        skipWs(json, pos);

        if (key == field) {
            valuePos = pos;
            return true;
        }

        if (!skipJsonValue(json, pos)) {
            return false;
        }
        skipWs(json, pos);
        if (pos < json.size() && json[pos] == ',') {
            ++pos;
        }
    }

    return false;
}

bool getStringField(const std::string &json,
                    const std::string &field,
                    std::string &value)
{
    std::size_t pos = 0;
    if (!findFieldStart(json, field, pos)) {
        return false;
    }
    return parseStringLiteral(json, pos, value);
}

bool getNumberField(const std::string &json,
                    const std::string &field,
                    std::uint32_t &value)
{
    std::size_t pos = 0;
    if (!findFieldStart(json, field, pos)) {
        return false;
    }

    std::size_t end = pos;
    while (end < json.size() &&
           (std::isdigit(static_cast<unsigned char>(json[end])) != 0 ||
            json[end] == '+')) {
        ++end;
    }
    if (end == pos) {
        return false;
    }

    try {
        value = static_cast<std::uint32_t>(
            std::stoul(json.substr(pos, end - pos)));
    } catch (...) {
        return false;
    }
    return true;
}

IncomingType typeFromString(const std::string &type)
{
    if (type == "heartbeat") {
        return IncomingType::Heartbeat;
    }
    if (type == "heartbeat_ack") {
        return IncomingType::HeartbeatAck;
    }
    if (type == "status") {
        return IncomingType::Status;
    }
    if (type == "fault") {
        return IncomingType::Fault;
    }
    if (type == "reply") {
        return IncomingType::State;
    }
    return IncomingType::Unknown;
}

}  // namespace

std::string JsonProtocol::buildDiscoveryReply(std::uint16_t tcpPort)
{
    std::ostringstream out;
    out << "{\"type\":\"robot_master\",\"tcp_port\":" << tcpPort << "}";
    return out.str();
}

std::string JsonProtocol::buildCommand(const std::string &cmdId,
                                       const std::string &command)
{
    std::ostringstream out;
    out << "{\"cmd_id\":\"" << escape(cmdId)
        << "\",\"command\":\"" << escape(command) << "\"}";
    return out.str();
}

std::string JsonProtocol::buildHeartbeatAck()
{
    return "{\"type\":\"heartbeat_ack\"}";
}

bool JsonProtocol::parseIncoming(const std::string &json,
                                 IncomingMessage &message,
                                 std::string &error)
{
    message = IncomingMessage{};
    message.rawJson = json;
    error.clear();

    std::size_t pos = 0;
    skipWs(json, pos);
    if (pos >= json.size() || json[pos] != '{') {
        error = "not a JSON object";
        return false;
    }

    getStringField(json, "type", message.rawType);
    getStringField(json, "cmd_id", message.cmdId);
    getStringField(json, "state", message.state);
    getStringField(json, "motor", message.motor);
    getStringField(json, "device_id", message.deviceId);
    getNumberField(json, "fault", message.fault);

    message.type = typeFromString(message.rawType);
    if (message.type == IncomingType::Unknown && !message.state.empty()) {
        message.type = IncomingType::State;
    }
    if (message.type == IncomingType::Unknown &&
        message.rawType.empty() &&
        message.cmdId.empty() &&
        message.state.empty()) {
        error = "no known fields";
        return false;
    }

    return true;
}

std::string JsonProtocol::escape(const std::string &value)
{
    std::string out;
    out.reserve(value.size() + 8);
    for (char c : value) {
        switch (c) {
        case '"':
            out += "\\\"";
            break;
        case '\\':
            out += "\\\\";
            break;
        case '\b':
            out += "\\b";
            break;
        case '\f':
            out += "\\f";
            break;
        case '\n':
            out += "\\n";
            break;
        case '\r':
            out += "\\r";
            break;
        case '\t':
            out += "\\t";
            break;
        default:
            if (static_cast<unsigned char>(c) < 0x20U) {
                out += "?";
            } else {
                out.push_back(c);
            }
            break;
        }
    }
    return out;
}

}  // namespace robot_control
