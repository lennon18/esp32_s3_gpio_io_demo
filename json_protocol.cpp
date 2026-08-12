#include "json_protocol.h"

#include <cctype>
#include <map>
#include <sstream>

namespace robot_control {
namespace {

using FieldMap = std::map<std::string, std::string>;

void skipWs(const std::string &text, std::size_t &pos)
{
    while (pos < text.size() &&
           std::isspace(static_cast<unsigned char>(text[pos])) != 0) {
        ++pos;
    }
}

bool isHex(char value)
{
    return (value >= '0' && value <= '9') ||
           (value >= 'a' && value <= 'f') ||
           (value >= 'A' && value <= 'F');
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
        unsigned char byte = static_cast<unsigned char>(text[pos++]);
        if (byte == '"') {
            return true;
        }
        if (byte < 0x20U) {
            return false;
        }
        if (byte != '\\') {
            value.push_back(static_cast<char>(byte));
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
            if (pos + 4U > text.size()) {
                return false;
            }
            for (std::size_t i = 0; i < 4U; ++i) {
                if (!isHex(text[pos + i])) {
                    return false;
                }
            }
            pos += 4U;
            value.push_back('?');
            break;
        default:
            return false;
        }
    }
    return false;
}

bool isValidNumber(const std::string &text,
                   std::size_t begin,
                   std::size_t end)
{
    std::size_t pos = begin;
    if (pos < end && text[pos] == '-') {
        ++pos;
    }
    if (pos >= end) {
        return false;
    }

    if (text[pos] == '0') {
        ++pos;
        if (pos < end &&
            std::isdigit(static_cast<unsigned char>(text[pos])) != 0) {
            return false;
        }
    } else {
        if (text[pos] < '1' || text[pos] > '9') {
            return false;
        }
        while (pos < end &&
               std::isdigit(static_cast<unsigned char>(text[pos])) != 0) {
            ++pos;
        }
    }

    if (pos < end && text[pos] == '.') {
        ++pos;
        std::size_t fractionStart = pos;
        while (pos < end &&
               std::isdigit(static_cast<unsigned char>(text[pos])) != 0) {
            ++pos;
        }
        if (pos == fractionStart) {
            return false;
        }
    }

    if (pos < end && (text[pos] == 'e' || text[pos] == 'E')) {
        ++pos;
        if (pos < end && (text[pos] == '+' || text[pos] == '-')) {
            ++pos;
        }
        std::size_t exponentStart = pos;
        while (pos < end &&
               std::isdigit(static_cast<unsigned char>(text[pos])) != 0) {
            ++pos;
        }
        if (pos == exponentStart) {
            return false;
        }
    }

    return pos == end;
}

bool consumeJsonValue(const std::string &text, std::size_t &pos);

bool consumeJsonObject(const std::string &text, std::size_t &pos)
{
    if (pos >= text.size() || text[pos] != '{') {
        return false;
    }
    ++pos;
    skipWs(text, pos);
    if (pos < text.size() && text[pos] == '}') {
        ++pos;
        return true;
    }

    while (pos < text.size()) {
        std::string key;
        if (!parseStringLiteral(text, pos, key)) {
            return false;
        }
        skipWs(text, pos);
        if (pos >= text.size() || text[pos++] != ':') {
            return false;
        }
        if (!consumeJsonValue(text, pos)) {
            return false;
        }
        skipWs(text, pos);
        if (pos < text.size() && text[pos] == ',') {
            ++pos;
            skipWs(text, pos);
            continue;
        }
        if (pos < text.size() && text[pos] == '}') {
            ++pos;
            return true;
        }
        return false;
    }
    return false;
}

bool consumeJsonArray(const std::string &text, std::size_t &pos)
{
    if (pos >= text.size() || text[pos] != '[') {
        return false;
    }
    ++pos;
    skipWs(text, pos);
    if (pos < text.size() && text[pos] == ']') {
        ++pos;
        return true;
    }

    while (pos < text.size()) {
        if (!consumeJsonValue(text, pos)) {
            return false;
        }
        skipWs(text, pos);
        if (pos < text.size() && text[pos] == ',') {
            ++pos;
            skipWs(text, pos);
            continue;
        }
        if (pos < text.size() && text[pos] == ']') {
            ++pos;
            return true;
        }
        return false;
    }
    return false;
}

bool consumeJsonValue(const std::string &text, std::size_t &pos)
{
    skipWs(text, pos);
    if (pos >= text.size()) {
        return false;
    }

    if (text[pos] == '"') {
        std::string ignored;
        return parseStringLiteral(text, pos, ignored);
    }
    if (text[pos] == '{') {
        return consumeJsonObject(text, pos);
    }
    if (text[pos] == '[') {
        return consumeJsonArray(text, pos);
    }

    std::size_t begin = pos;
    while (pos < text.size() &&
           text[pos] != ',' && text[pos] != '}' && text[pos] != ']' &&
           std::isspace(static_cast<unsigned char>(text[pos])) == 0) {
        ++pos;
    }
    if (begin == pos) {
        return false;
    }

    const std::string token = text.substr(begin, pos - begin);
    return token == "true" || token == "false" || token == "null" ||
           isValidNumber(text, begin, pos);
}

bool parseTopLevelObject(const std::string &json,
                         FieldMap &fields,
                         std::string &error)
{
    fields.clear();
    std::size_t pos = 0;
    skipWs(json, pos);
    if (pos >= json.size() || json[pos] != '{') {
        error = "not a JSON object";
        return false;
    }
    ++pos;
    skipWs(json, pos);
    if (pos < json.size() && json[pos] == '}') {
        ++pos;
        skipWs(json, pos);
        if (pos != json.size()) {
            error = "trailing data after JSON object";
            return false;
        }
        return true;
    }

    while (pos < json.size()) {
        std::string key;
        if (!parseStringLiteral(json, pos, key)) {
            error = "invalid object key";
            return false;
        }
        skipWs(json, pos);
        if (pos >= json.size() || json[pos++] != ':') {
            error = "missing colon after object key";
            return false;
        }
        skipWs(json, pos);

        std::size_t valueBegin = pos;
        if (!consumeJsonValue(json, pos)) {
            error = "invalid value for field: " + key;
            return false;
        }
        std::size_t valueEnd = pos;
        if (!fields.emplace(key,
                            json.substr(valueBegin, valueEnd - valueBegin))
                 .second) {
            error = "duplicate field: " + key;
            return false;
        }

        skipWs(json, pos);
        if (pos < json.size() && json[pos] == ',') {
            ++pos;
            skipWs(json, pos);
            continue;
        }
        if (pos < json.size() && json[pos] == '}') {
            ++pos;
            skipWs(json, pos);
            if (pos != json.size()) {
                error = "trailing data after JSON object";
                return false;
            }
            return true;
        }
        error = "missing comma or closing brace";
        return false;
    }

    error = "unterminated JSON object";
    return false;
}

bool readString(const FieldMap &fields,
                const std::string &name,
                std::string &value)
{
    auto it = fields.find(name);
    if (it == fields.end()) {
        return false;
    }
    std::size_t pos = 0;
    if (!parseStringLiteral(it->second, pos, value)) {
        return false;
    }
    skipWs(it->second, pos);
    return pos == it->second.size();
}

bool readBool(const FieldMap &fields,
              const std::string &name,
              bool &value)
{
    auto it = fields.find(name);
    if (it == fields.end()) {
        return false;
    }
    if (it->second == "true") {
        value = true;
        return true;
    }
    if (it->second == "false") {
        value = false;
        return true;
    }
    return false;
}

IncomingType typeFromString(const std::string &type)
{
    if (type == "online") {
        return IncomingType::Online;
    }
    if (type == "heartbeat") {
        return IncomingType::Heartbeat;
    }
    if (type == "alive") {
        return IncomingType::Alive;
    }
    if (type == "auth_hello") {
        return IncomingType::AuthHello;
    }
    if (type == "auth_challenge") {
        return IncomingType::AuthChallenge;
    }
    if (type == "auth_response") {
        return IncomingType::AuthResponse;
    }
    if (type == "auth_ok") {
        return IncomingType::AuthOk;
    }
    if (type == "status") {
        return IncomingType::Status;
    }
    if (type == "fault") {
        return IncomingType::Fault;
    }
    return IncomingType::Unknown;
}

}  // namespace

std::string JsonProtocol::buildDiscoveryReply(std::uint16_t tcpPort)
{
    std::ostringstream out;
    out << "{\"type\":\"robot_master\",\"tcp_port\":" << tcpPort
        << "}";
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

std::string JsonProtocol::buildAlive()
{
    return "{\"type\":\"alive\"}";
}

std::string JsonProtocol::buildAuthChallenge(
    const std::string &clientNonce,
    const std::string &serverNonce,
    const std::string &serverProof)
{
    return "{\"type\":\"auth_challenge\",\"client_nonce\":\"" +
           escape(clientNonce) + "\",\"server_nonce\":\"" +
           escape(serverNonce) + "\",\"server_proof\":\"" +
           escape(serverProof) + "\"}";
}

std::string JsonProtocol::buildAuthOk()
{
    return "{\"type\":\"auth_ok\"}";
}

bool JsonProtocol::parseIncoming(const std::string &json,
                                 IncomingMessage &message,
                                 std::string &error)
{
    message = IncomingMessage{};
    message.rawJson = json;
    error.clear();

    FieldMap fields;
    if (!parseTopLevelObject(json, fields, error)) {
        return false;
    }

    readString(fields, "type", message.rawType);
    readString(fields, "cmd_id", message.cmdId);
    readString(fields, "command", message.command);
    readString(fields, "state", message.state);
    readString(fields, "left", message.left);
    readString(fields, "right", message.right);
    readString(fields, "motor", message.motor);
    readString(fields, "client_nonce", message.clientNonce);
    readString(fields, "server_nonce", message.serverNonce);
    readString(fields, "client_proof", message.clientProof);
    readString(fields, "server_proof", message.serverProof);

    auto fault = fields.find("fault");
    if (fault != fields.end()) {
        message.faults = fault->second;
    }

    auto online = fields.find("online");
    if (online != fields.end()) {
        message.hasOnline = readBool(fields, "online", message.online);
        if (!message.hasOnline) {
            error = "online field is not boolean";
            return false;
        }
    }

    auto rightEnabled = fields.find("right_enabled");
    if (rightEnabled != fields.end()) {
        message.hasRightEnabled =
            readBool(fields, "right_enabled", message.rightEnabled);
        if (!message.hasRightEnabled) {
            error = "right_enabled field is not boolean";
            return false;
        }
    }

    message.type = typeFromString(message.rawType);
    if (message.type == IncomingType::Unknown &&
        !message.rawType.empty()) {
        error = "unknown message type: " + message.rawType;
        return false;
    }
    if (message.type == IncomingType::Unknown && !message.command.empty()) {
        message.type = IncomingType::Command;
    }
    if (message.type == IncomingType::Unknown && !message.state.empty()) {
        message.type = IncomingType::State;
    }

    if (message.type == IncomingType::State && message.cmdId.empty()) {
        error = "state response missing cmd_id";
        return false;
    }
    if (message.type == IncomingType::Command && message.cmdId.empty()) {
        error = "command missing cmd_id";
        return false;
    }
    if (message.type == IncomingType::AuthHello &&
        message.clientNonce.empty()) {
        error = "auth_hello missing client_nonce";
        return false;
    }
    if (message.type == IncomingType::AuthChallenge &&
        (message.clientNonce.empty() || message.serverNonce.empty() ||
         message.serverProof.empty())) {
        error = "auth_challenge missing required field";
        return false;
    }
    if (message.type == IncomingType::AuthResponse &&
        message.clientProof.empty()) {
        error = "auth_response missing client_proof";
        return false;
    }
    if (message.type == IncomingType::Unknown &&
        message.rawType.empty() && message.cmdId.empty() &&
        message.state.empty() && message.left.empty() &&
        message.right.empty() && message.command.empty()) {
        error = "no known fields";
        return false;
    }

    return true;
}

std::string JsonProtocol::escape(const std::string &value)
{
    std::string out;
    out.reserve(value.size() + 8U);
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
