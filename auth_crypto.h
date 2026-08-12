#pragma once

#include <string>

namespace robot_control {

class AuthCrypto {
public:
    static bool validKey(const std::string &keyHex);
    static bool validNonce(const std::string &nonceHex);
    static bool validProof(const std::string &proofHex);
    static bool randomNonce(std::string &nonceHex);
    static bool buildProof(const std::string &keyHex,
                           const std::string &role,
                           const std::string &clientNonce,
                           const std::string &serverNonce,
                           std::string &proofHex);
    static bool constantTimeEqual(const std::string &expected,
                                  const std::string &received);
};

}  // namespace robot_control
