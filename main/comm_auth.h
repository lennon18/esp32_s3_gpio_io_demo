#pragma once

#include <stdbool.h>
#include <stddef.h>

#define COMM_AUTH_KEY_HEX_LEN 64
#define COMM_AUTH_NONCE_HEX_LEN 32
#define COMM_AUTH_PROOF_HEX_LEN 64

bool comm_auth_key_is_valid(const char *key_hex);

bool comm_auth_generate_nonce(char output[COMM_AUTH_NONCE_HEX_LEN + 1]);

bool comm_auth_build_proof(
    const char *key_hex,
    const char *role,
    const char *client_nonce,
    const char *server_nonce,
    char output[COMM_AUTH_PROOF_HEX_LEN + 1]);

bool comm_auth_verify_proof(const char *expected,
                            const char *received);
