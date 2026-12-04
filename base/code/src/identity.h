#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IDENTITY_MAX_PEERS 8

typedef struct {
    uint16_t address;
    bool main;
    uint16_t next;
    uint8_t peer_count;
    uint16_t peers[IDENTITY_MAX_PEERS];
} identity_t;

void identity_load(void);

const identity_t *identity_get(void);

bool identity_store(const identity_t *identity);

#ifdef __cplusplus
}
#endif
