#include "comm_auth.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_random.h"
#include "mbedtls/md.h"

static int hex_value(char value)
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

static bool decode_hex(const char *input,
                       size_t input_length,
                       uint8_t *output,
                       size_t output_length)
{
    if (input == NULL || output == NULL ||
        input_length != output_length * 2U) {
        return false;
    }

    for (size_t i = 0; i < output_length; ++i) {
        int high = hex_value(input[i * 2U]);
        int low = hex_value(input[i * 2U + 1U]);
        if (high < 0 || low < 0) {
            return false;
        }
        output[i] = (uint8_t)((high << 4) | low);
    }
    return true;
}

static void encode_hex(const uint8_t *input,
                       size_t input_length,
                       char *output)
{
    static const char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < input_length; ++i) {
        output[i * 2U] = digits[input[i] >> 4];
        output[i * 2U + 1U] = digits[input[i] & 0x0FU];
    }
    output[input_length * 2U] = '\0';
}

bool comm_auth_key_is_valid(const char *key_hex)
{
    if (key_hex == NULL ||
        strnlen(key_hex, COMM_AUTH_KEY_HEX_LEN + 1U) !=
            COMM_AUTH_KEY_HEX_LEN) {
        return false;
    }

    uint8_t decoded[COMM_AUTH_KEY_HEX_LEN / 2U];
    return decode_hex(key_hex,
                      COMM_AUTH_KEY_HEX_LEN,
                      decoded,
                      sizeof(decoded));
}

bool comm_auth_generate_nonce(char output[COMM_AUTH_NONCE_HEX_LEN + 1])
{
    if (output == NULL) {
        return false;
    }

    uint8_t random_bytes[COMM_AUTH_NONCE_HEX_LEN / 2U];
    esp_fill_random(random_bytes, sizeof(random_bytes));
    encode_hex(random_bytes, sizeof(random_bytes), output);
    return true;
}

bool comm_auth_build_proof(
    const char *key_hex,
    const char *role,
    const char *client_nonce,
    const char *server_nonce,
    char output[COMM_AUTH_PROOF_HEX_LEN + 1])
{
    if (!comm_auth_key_is_valid(key_hex) || role == NULL ||
        client_nonce == NULL || server_nonce == NULL || output == NULL ||
        strlen(client_nonce) != COMM_AUTH_NONCE_HEX_LEN ||
        strlen(server_nonce) != COMM_AUTH_NONCE_HEX_LEN) {
        return false;
    }

    uint8_t key[COMM_AUTH_KEY_HEX_LEN / 2U];
    uint8_t client_nonce_bytes[COMM_AUTH_NONCE_HEX_LEN / 2U];
    uint8_t server_nonce_bytes[COMM_AUTH_NONCE_HEX_LEN / 2U];
    uint8_t digest[COMM_AUTH_PROOF_HEX_LEN / 2U];
    if (!decode_hex(key_hex, COMM_AUTH_KEY_HEX_LEN, key, sizeof(key)) ||
        !decode_hex(client_nonce,
                    COMM_AUTH_NONCE_HEX_LEN,
                    client_nonce_bytes,
                    sizeof(client_nonce_bytes)) ||
        !decode_hex(server_nonce,
                    COMM_AUTH_NONCE_HEX_LEN,
                    server_nonce_bytes,
                    sizeof(server_nonce_bytes))) {
        return false;
    }

    char message[16U + COMM_AUTH_NONCE_HEX_LEN * 2U];
    int written = snprintf(message,
                           sizeof(message),
                           "%s|%s|%s",
                           role,
                           client_nonce,
                           server_nonce);
    if (written <= 0 || (size_t)written >= sizeof(message)) {
        return false;
    }

    const mbedtls_md_info_t *sha256 =
        mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    if (sha256 == NULL ||
        mbedtls_md_hmac(sha256,
                        key,
                        sizeof(key),
                        (const unsigned char *)message,
                        (size_t)written,
                        digest) != 0) {
        return false;
    }

    encode_hex(digest, sizeof(digest), output);
    return true;
}

bool comm_auth_verify_proof(const char *expected,
                            const char *received)
{
    if (expected == NULL || received == NULL ||
        strlen(expected) != COMM_AUTH_PROOF_HEX_LEN ||
        strlen(received) != COMM_AUTH_PROOF_HEX_LEN) {
        return false;
    }

    unsigned int difference = 0U;
    for (size_t i = 0; i < COMM_AUTH_PROOF_HEX_LEN; ++i) {
        difference |= (unsigned char)expected[i] ^
                      (unsigned char)received[i];
    }
    return difference == 0U;
}
