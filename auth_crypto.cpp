#include "auth_crypto.h"

#include <array>
#include <vector>

#include <windows.h>
#include <bcrypt.h>

namespace robot_control {
namespace {

constexpr std::size_t kKeyHexLength = 64U;
constexpr std::size_t kNonceHexLength = 32U;
constexpr std::size_t kProofHexLength = 64U;

int hexValue(char value)
{
    if (value >= '0' && value <= '9') {
        return value - '0';
    }
    if (value >= 'a' && value <= 'f') {
        return value - 'a' + 10;
    }
    if (value >= 'A' && value <= 'F') {
        return value - 'A' + 10;
    }
    return -1;
}

bool validHex(const std::string &value, std::size_t expectedLength)
{
    if (value.size() != expectedLength) {
        return false;
    }
    for (char c : value) {
        if (hexValue(c) < 0) {
            return false;
        }
    }
    return true;
}

bool decodeHex(const std::string &input, std::vector<UCHAR> &output)
{
    if ((input.size() % 2U) != 0U) {
        return false;
    }
    output.resize(input.size() / 2U);
    for (std::size_t i = 0; i < output.size(); ++i) {
        int high = hexValue(input[i * 2U]);
        int low = hexValue(input[i * 2U + 1U]);
        if (high < 0 || low < 0) {
            return false;
        }
        output[i] = static_cast<UCHAR>((high << 4) | low);
    }
    return true;
}

std::string encodeHex(const UCHAR *data, std::size_t length)
{
    static constexpr char digits[] = "0123456789abcdef";
    std::string output(length * 2U, '0');
    for (std::size_t i = 0; i < length; ++i) {
        output[i * 2U] = digits[data[i] >> 4U];
        output[i * 2U + 1U] = digits[data[i] & 0x0FU];
    }
    return output;
}

}  // namespace

bool AuthCrypto::validKey(const std::string &keyHex)
{
    return validHex(keyHex, kKeyHexLength);
}

bool AuthCrypto::validNonce(const std::string &nonceHex)
{
    return validHex(nonceHex, kNonceHexLength);
}

bool AuthCrypto::validProof(const std::string &proofHex)
{
    return validHex(proofHex, kProofHexLength);
}

bool AuthCrypto::randomNonce(std::string &nonceHex)
{
    std::array<UCHAR, kNonceHexLength / 2U> bytes{};
    NTSTATUS result = BCryptGenRandom(nullptr,
                                      bytes.data(),
                                      static_cast<ULONG>(bytes.size()),
                                      BCRYPT_USE_SYSTEM_PREFERRED_RNG);
    if (result < 0) {
        nonceHex.clear();
        return false;
    }
    nonceHex = encodeHex(bytes.data(), bytes.size());
    return true;
}

bool AuthCrypto::buildProof(const std::string &keyHex,
                            const std::string &role,
                            const std::string &clientNonce,
                            const std::string &serverNonce,
                            std::string &proofHex)
{
    proofHex.clear();
    if (!validKey(keyHex) || !validNonce(clientNonce) ||
        !validNonce(serverNonce) ||
        (role != "server" && role != "client")) {
        return false;
    }

    std::vector<UCHAR> key;
    if (!decodeHex(keyHex, key)) {
        return false;
    }
    const std::string message =
        role + "|" + clientNonce + "|" + serverNonce;

    BCRYPT_ALG_HANDLE algorithm = nullptr;
    BCRYPT_HASH_HANDLE hash = nullptr;
    std::vector<UCHAR> object;
    std::vector<UCHAR> digest;
    bool ok = false;

    if (BCryptOpenAlgorithmProvider(&algorithm,
                                    BCRYPT_SHA256_ALGORITHM,
                                    nullptr,
                                    BCRYPT_ALG_HANDLE_HMAC_FLAG) >= 0) {
        DWORD objectLength = 0;
        DWORD digestLength = 0;
        DWORD bytesWritten = 0;
        if (BCryptGetProperty(algorithm,
                              BCRYPT_OBJECT_LENGTH,
                              reinterpret_cast<PUCHAR>(&objectLength),
                              sizeof(objectLength),
                              &bytesWritten,
                              0) >= 0 &&
            BCryptGetProperty(algorithm,
                              BCRYPT_HASH_LENGTH,
                              reinterpret_cast<PUCHAR>(&digestLength),
                              sizeof(digestLength),
                              &bytesWritten,
                              0) >= 0 &&
            digestLength == kProofHexLength / 2U) {
            object.resize(objectLength);
            digest.resize(digestLength);
            if (BCryptCreateHash(algorithm,
                                 &hash,
                                 object.data(),
                                 objectLength,
                                 key.data(),
                                 static_cast<ULONG>(key.size()),
                                 0) >= 0 &&
                BCryptHashData(
                    hash,
                    reinterpret_cast<PUCHAR>(
                        const_cast<char *>(message.data())),
                    static_cast<ULONG>(message.size()),
                    0) >= 0 &&
                BCryptFinishHash(hash,
                                 digest.data(),
                                 digestLength,
                                 0) >= 0) {
                proofHex = encodeHex(digest.data(), digest.size());
                ok = true;
            }
        }
    }

    if (hash != nullptr) {
        BCryptDestroyHash(hash);
    }
    if (algorithm != nullptr) {
        BCryptCloseAlgorithmProvider(algorithm, 0);
    }
    return ok;
}

bool AuthCrypto::constantTimeEqual(const std::string &expected,
                                   const std::string &received)
{
    if (expected.size() != received.size()) {
        return false;
    }
    unsigned int difference = 0U;
    for (std::size_t i = 0; i < expected.size(); ++i) {
        difference |= static_cast<unsigned char>(expected[i]) ^
                      static_cast<unsigned char>(received[i]);
    }
    return difference == 0U;
}

}  // namespace robot_control
