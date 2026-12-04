#include "identity.h"

#include <string.h>

#include "esp_log.h"
#include "nvs.h"

#include "config.h"

static const char *TAG = "IDENTITY";

#define NVS_NAMESPACE "anchor"
#define NVS_KEY       "identity"
#define BLOB_VERSION  1

#define BLOB_HEADER_LEN 7
#define BLOB_MAX_LEN    (BLOB_HEADER_LEN + 2 * IDENTITY_MAX_PEERS)

static identity_t s_identity;

static size_t encode(const identity_t *identity, uint8_t out[BLOB_MAX_LEN])
{
    out[0] = BLOB_VERSION;
    out[1] = identity->main ? 1 : 0;
    out[2] = (uint8_t)(identity->address & 0xff);
    out[3] = (uint8_t)(identity->address >> 8);
    out[4] = (uint8_t)(identity->next & 0xff);
    out[5] = (uint8_t)(identity->next >> 8);
    out[6] = identity->peer_count;
    for (uint8_t i = 0; i < identity->peer_count; i++) {
        out[BLOB_HEADER_LEN + 2 * i] = (uint8_t)(identity->peers[i] & 0xff);
        out[BLOB_HEADER_LEN + 2 * i + 1] = (uint8_t)(identity->peers[i] >> 8);
    }
    return BLOB_HEADER_LEN + 2 * (size_t)identity->peer_count;
}

static bool decode(const uint8_t *in, size_t len, identity_t *identity)
{
    if (len < BLOB_HEADER_LEN || in[0] != BLOB_VERSION || in[6] > IDENTITY_MAX_PEERS ||
        len < BLOB_HEADER_LEN + 2 * (size_t)in[6]) {
        return false;
    }

    memset(identity, 0, sizeof(*identity));
    identity->main = in[1] != 0;
    identity->address = (uint16_t)(in[2] | (in[3] << 8));
    identity->next = (uint16_t)(in[4] | (in[5] << 8));
    identity->peer_count = in[6];
    for (uint8_t i = 0; i < identity->peer_count; i++) {
        identity->peers[i] = (uint16_t)(in[BLOB_HEADER_LEN + 2 * i] | (in[BLOB_HEADER_LEN + 2 * i + 1] << 8));
    }
    return true;
}

static bool valid(const identity_t *identity)
{
    return identity->address > 0 && identity->address < RANGING_FIRST_TAG_ADDRESS &&
           identity->next < RANGING_FIRST_TAG_ADDRESS && identity->next != identity->address &&
           identity->peer_count <= IDENTITY_MAX_PEERS;
}

static void from_config(identity_t *identity)
{
    static const uint16_t peers[] = ANCHOR_PEERS;
    const size_t count = sizeof(peers) / sizeof(peers[0]);

    memset(identity, 0, sizeof(*identity));
    identity->address = ANCHOR_ADDRESS;
    identity->main = ANCHOR_IS_MAIN;
    identity->next = ANCHOR_NEXT_ADDRESS;
    for (size_t i = 0; i < count && identity->peer_count < IDENTITY_MAX_PEERS; i++) {
        identity->peers[identity->peer_count++] = peers[i];
    }
}

bool identity_store(const identity_t *identity)
{
    if (!valid(identity)) {
        ESP_LOGW(TAG, "refusing identity with address %u, next %u", identity->address, identity->next);
        return false;
    }

    nvs_handle_t nvs;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs) != ESP_OK) {
        ESP_LOGW(TAG, "cannot open nvs");
        return false;
    }

    uint8_t blob[BLOB_MAX_LEN];
    const size_t len = encode(identity, blob);
    const bool stored = nvs_set_blob(nvs, NVS_KEY, blob, len) == ESP_OK && nvs_commit(nvs) == ESP_OK;
    nvs_close(nvs);
    return stored;
}

void identity_load(void)
{
    uint8_t blob[BLOB_MAX_LEN];
    size_t len = sizeof(blob);
    bool found = false;

    nvs_handle_t nvs;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &nvs) == ESP_OK) {
        found = nvs_get_blob(nvs, NVS_KEY, blob, &len) == ESP_OK && decode(blob, len, &s_identity) &&
                valid(&s_identity);
        nvs_close(nvs);
    }

    if (!found) {
        from_config(&s_identity);
        ESP_LOGW(TAG, "no identity stored, taking config.h: address %u", s_identity.address);
        identity_store(&s_identity);
    }

    ESP_LOGI(TAG, "address %u%s, next %u, %u peers", s_identity.address, s_identity.main ? " (main)" : "",
             s_identity.next, s_identity.peer_count);
}

const identity_t *identity_get(void)
{
    return &s_identity;
}
