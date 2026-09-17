#include "ranging.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"

#include <DW1000Ng.hpp>
#include <DW1000NgRTLS.hpp>
#include <DW1000NgRanging.hpp>
#include <DW1000NgUtils.hpp>

#include "config.h"
#include "uwb_profile.h"

static const char *TAG = "RANGING";

#ifdef RANGING_TX_PROBE
static void ranging_tx_probe(void);
#endif

/* Anchors must let blink frames through, they carry no destination address. */
static frame_filtering_configuration_t ANCHOR_FRAME_FILTER = {
    false,
    false,
    true,
    false,
    false,
    false,
    false,
    true /* allow blink frames */
};

static uint16_t s_antenna_delay;

/* --------------------------------------------------------- tag registry -- */

typedef struct {
    byte eui[8]; /* as carried in the blink frame, least significant byte first */
    uint16_t address;
    bool used;
    bool reported;
} tag_slot_t;

static tag_slot_t s_tags[RANGING_MAX_TAGS];

static void eui_to_hex(const byte eui[8], char out[RANGING_EUI_HEX_LEN])
{
    /* print most significant byte first, the order EUIs are usually written in */
    for (int i = 0; i < 8; i++) {
        snprintf(out + i * 2, 3, "%02x", eui[7 - i]);
    }
}

#if ANCHOR_IS_MAIN
/**
 * Short addresses are handed out sequentially and kept for as long as the anchor
 * runs, so a tag keeps the same address across blinks and every anchor in the
 * chain reports measurements under the same identity.
 */
static uint16_t assign_short_address(const byte eui[8])
{
    for (int i = 0; i < RANGING_MAX_TAGS; i++) {
        if (s_tags[i].used && memcmp(s_tags[i].eui, eui, 8) == 0) {
            return s_tags[i].address;
        }
    }
    for (int i = 0; i < RANGING_MAX_TAGS; i++) {
        if (!s_tags[i].used) {
            memcpy(s_tags[i].eui, eui, 8);
            s_tags[i].address = RANGING_FIRST_TAG_ADDRESS + i;
            s_tags[i].used = true;
            s_tags[i].reported = false;
            ESP_LOGI(TAG, "new tag, short address %u", s_tags[i].address);
            return s_tags[i].address;
        }
    }
    ESP_LOGW(TAG, "tag table full, reusing slot 0");
    memcpy(s_tags[0].eui, eui, 8);
    s_tags[0].reported = false;
    return s_tags[0].address;
}

#endif

bool ranging_take_new_tag(ranging_tag_t *out)
{
    for (int i = 0; i < RANGING_MAX_TAGS; i++) {
        if (s_tags[i].used && !s_tags[i].reported) {
            s_tags[i].reported = true;
            eui_to_hex(s_tags[i].eui, out->eui);
            out->address = s_tags[i].address;
            return true;
        }
    }
    return false;
}

/* ------------------------------------------------------------- filtering -- */

/* A single multipath reflection can add meters to one exchange, so report the
   median of the last few rather than the raw value. */
#define RANGING_WINDOW 5

typedef struct {
    uint16_t address;
    double samples[RANGING_WINDOW];
    uint8_t count;
    uint8_t next;
} filter_t;

static filter_t s_filters[RANGING_MAX_TAGS];

static filter_t *filter_for(uint16_t address)
{
    for (int i = 0; i < RANGING_MAX_TAGS; i++) {
        if (s_filters[i].count > 0 && s_filters[i].address == address) {
            return &s_filters[i];
        }
    }
    for (int i = 0; i < RANGING_MAX_TAGS; i++) {
        if (s_filters[i].count == 0) {
            s_filters[i].address = address;
            return &s_filters[i];
        }
    }
    s_filters[0].address = address;
    s_filters[0].count = 0;
    s_filters[0].next = 0;
    return &s_filters[0];
}

static double median_of(double *values, uint8_t n)
{
    double sorted[RANGING_WINDOW];
    memcpy(sorted, values, n * sizeof(double));
    for (uint8_t i = 1; i < n; i++) {
        const double key = sorted[i];
        int8_t j = i - 1;
        while (j >= 0 && sorted[j] > key) {
            sorted[j + 1] = sorted[j];
            j--;
        }
        sorted[j + 1] = key;
    }
    return sorted[n / 2];
}

static double filter_push(uint16_t address, double range)
{
    filter_t *filter = filter_for(address);
    filter->samples[filter->next] = range;
    filter->next = (filter->next + 1) % RANGING_WINDOW;
    if (filter->count < RANGING_WINDOW) {
        filter->count++;
    }
    return median_of(filter->samples, filter->count);
}

/* ------------------------------------------------------------------ init -- */

void ranging_set_antenna_delay(uint16_t antenna_delay)
{
    s_antenna_delay = antenna_delay;
    DW1000Ng::setAntennaDelay(antenna_delay);
    ESP_LOGI(TAG, "antenna delay %u", antenna_delay);
}

uint16_t ranging_get_antenna_delay(void)
{
    return s_antenna_delay;
}

void ranging_init(uint16_t antenna_delay)
{
    DW1000Ng::initializeNoInterrupt(DW1000_PIN_SS, DW1000_PIN_RST);
    DW1000Ng::applyConfiguration(UWB_RADIO_CONFIG);
    DW1000Ng::enableFrameFiltering(ANCHOR_FRAME_FILTER);

    /* EUI from the wifi MAC so every anchor is unique without hand editing */
    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_STA));
    byte eui[8] = {mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], 0x00, 0x01};
    DW1000Ng::setEUI(eui);

    /* Without these an anchor blocks forever waiting for a frame that a tag
       walking out of range will never send. They scale with the airtime of a
       frame, so they come from the profile. */
    DW1000Ng::setPreambleDetectionTimeout(UWB_PREAMBLE_DETECTION_TIMEOUT);
    DW1000Ng::setSfdDetectionTimeout(UWB_SFD_DETECTION_TIMEOUT);
    DW1000Ng::setReceiveFrameWaitTimeoutPeriod(UWB_RECEIVE_FRAME_TIMEOUT_US);

    DW1000Ng::setNetworkId(RTLS_APP_ID);
    DW1000Ng::setDeviceAddress(ANCHOR_ADDRESS);

    ranging_set_antenna_delay(antenna_delay);

    ESP_LOGI(TAG, "radio profile: %s", UWB_PROFILE_NAME);

    char msg[128];
    DW1000Ng::getPrintableDeviceIdentifier(msg);
    ESP_LOGI(TAG, "Device ID: %s", msg);
    DW1000Ng::getPrintableExtendedUniqueIdentifier(msg);
    ESP_LOGI(TAG, "Unique ID: %s", msg);
    DW1000Ng::getPrintableNetworkIdAndShortAddress(msg);
    ESP_LOGI(TAG, "Network ID & Device Address: %s", msg);
    DW1000Ng::getPrintableDeviceMode(msg);
    ESP_LOGI(TAG, "Device mode: %s", msg);

#ifdef RANGING_TX_PROBE
    ranging_tx_probe();
#endif

#if ANCHOR_IS_MAIN
    ESP_LOGI(TAG, "main anchor %d, hands the tag over to anchor %d", ANCHOR_ADDRESS, ANCHOR_NEXT_ADDRESS);
#elif ANCHOR_NEXT_ADDRESS
    ESP_LOGI(TAG, "anchor %d, hands the tag over to anchor %d", ANCHOR_ADDRESS, ANCHOR_NEXT_ADDRESS);
#else
    ESP_LOGI(TAG, "anchor %d, last of the chain", ANCHOR_ADDRESS);
#endif
}

#ifdef RANGING_TX_PROBE
/* ------------------------------------------------------ transmit probe -- */
/* Diagnostic build only. v1 showed that a lone immediate TX right after init
   always goes out, yet the real poll fails with HPDWARN about half the time
   and every TX reports done in ~100 us, which no 2048 symbol preamble can do.
   v2 measures instead of assuming: raw register readback, TX bursts at two
   SPI clocks to expose a marginal bus, and TX issued while the receiver is
   still armed, which is the state the main loop is actually in. */

#include <DW1000NgRegisters.hpp>
#include <SPIporting.hpp>

static void probe_hex(const char *name, byte reg, uint16_t sub, uint16_t n)
{
    byte b[8] = {0};
    DW1000Ng::readRegisterRaw(reg, sub, b, n);
    char txt[24];
    int p = 0;
    for (int i = n - 1; i >= 0; i--) {
        p += snprintf(txt + p, sizeof(txt) - p, "%02x", b[i]);
    }
    ESP_LOGI(TAG, "  %-10s = %s", name, txt);
}

static void probe_clear_status(void)
{
    byte all[5] = {0xff, 0xff, 0xff, 0xff, 0xff};
    DW1000Ng::writeRegisterRaw(SYS_STATUS, NO_SUB, all, 5);
}

/* One immediate TX. True if TXFRS arrived within 50 ms; dumps the chip on failure. */
static bool probe_one_tx(int64_t *dur_us, bool dump_on_fail)
{
    byte payload[10] = {0x41, 0x88, 0x00, 0x9A, 0x60, 0x02, 0x00, ANCHOR_ADDRESS, 0x00, 0x21};
    probe_clear_status();
    DW1000Ng::setTransmitData(payload, sizeof(payload));
    const int64_t t0 = esp_timer_get_time();
    DW1000Ng::startTransmit();
    byte ctrl[4] = {0};
    DW1000Ng::readRegisterRaw(SYS_CTRL, NO_SUB, ctrl, 4);   /* what the chip actually latched */

    bool done = false;
    while (esp_timer_get_time() - t0 < 50000) {
        if (DW1000Ng::isTransmitDone()) { done = true; break; }
    }
    *dur_us = esp_timer_get_time() - t0;

    if (!done && dump_on_fail) {
        byte st[5] = {0};
        DW1000Ng::readRegisterRaw(SYS_STATUS, NO_SUB, st, 5);
        ESP_LOGW(TAG, "    FAIL  SYS_CTRL read back right after TXSTRT=%02x%02x%02x%02x   SYS_STATUS now=%02x%02x%02x%02x%02x",
                 ctrl[3], ctrl[2], ctrl[1], ctrl[0], st[4], st[3], st[2], st[1], st[0]);
    }
    DW1000Ng::forceTRxOff();
    probe_clear_status();
    return done;
}

static void probe_burst(const char *label, int n, bool rx_first, bool trxoff_before_tx)
{
    int ok = 0, shown = 0;
    int64_t mn = 1LL << 62, mx = 0, sum = 0;
    for (int i = 0; i < n; i++) {
        if (rx_first) {
            DW1000Ng::startReceive();
            delay(20);                       /* long enough for RXPTO to fire and RXAUTR to re-arm */
            if (trxoff_before_tx) DW1000Ng::forceTRxOff();
        }
        int64_t d = 0;
        if (probe_one_tx(&d, shown < 2)) {
            ok++; sum += d; if (d < mn) mn = d; if (d > mx) mx = d;
        } else {
            shown++;
        }
        delay(5);
    }
    if (ok) {
        ESP_LOGI(TAG, "  %s: %d/%d ok, TX took min %lld us, max %lld us, avg %lld us",
                 label, ok, n, (long long)mn, (long long)mx, (long long)(sum / ok));
    } else {
        ESP_LOGW(TAG, "  %s: 0/%d ok", label, n);
    }
}

static void ranging_tx_probe(void)
{
    ESP_LOGW(TAG, "===== TX PROBE v2 (diagnostic build) =====");
    probe_hex("TX_FCTRL",  TX_FCTRL,  NO_SUB, 5);
    probe_hex("SYS_CFG",   SYS_CFG,   NO_SUB, 4);
    probe_hex("CHAN_CTRL", CHAN_CTRL, NO_SUB, 4);
    probe_hex("DX_TIME",   DX_TIME,   NO_SUB, 5);
    probe_hex("SYS_STATUS", SYS_STATUS, NO_SUB, 5);
    probe_hex("SYS_CTRL",  SYS_CTRL,  NO_SUB, 4);

    probe_burst("A. immediate TX, receiver off, SPI 20 MHz", 40, false, false);
    SPIporting::setSPIspeed(SPIClock::SLOW);
    probe_burst("B. immediate TX, receiver off, SPI 2 MHz ", 40, false, false);
    SPIporting::setSPIspeed(SPIClock::FAST);
    probe_burst("C. RX armed 20 ms, then TX, NO trxoff,  20 MHz", 20, true, false);
    probe_burst("D. RX armed 20 ms, trxoff, then TX,     20 MHz", 20, true, true);
    SPIporting::setSPIspeed(SPIClock::SLOW);
    probe_burst("E. RX armed 20 ms, then TX, NO trxoff,   2 MHz", 20, true, false);
    SPIporting::setSPIspeed(SPIClock::FAST);

    probe_hex("TX_FCTRL", TX_FCTRL, NO_SUB, 5);
    ESP_LOGW(TAG, "===== END TX PROBE v2 =====");
}
#endif

/* ---------------------------------------------------------- self survey -- */

static const uint16_t s_peers[] = ANCHOR_PEERS;
static const size_t s_peer_count = sizeof(s_peers) / sizeof(s_peers[0]);
static size_t s_next_peer = 0;
static int64_t s_next_survey_us = 0;
static uint32_t s_survey_attempts = 0;
static uint32_t s_survey_answers = 0;

/**
 * Plays tag towards one peer. The peer is the one that computes and reports the
 * distance, so there is nothing to return: this side only pays the air time.
 */
static void survey_next_peer(void)
{
    /* The peer list gets copied from board to board, so tolerate this anchor's
       own address being left in it. Talking to yourself costs a full receive
       timeout and can never succeed. */
    for (size_t tried = 0; tried < s_peer_count; tried++) {
        const uint16_t peer = s_peers[s_next_peer];
        s_next_peer = (s_next_peer + 1) % s_peer_count;

        if (peer == ANCHOR_ADDRESS) {
            continue;
        }

        const RangeResult result = DW1000NgRTLS::tagRangeSingle(peer, UWB_FINAL_MESSAGE_DELAY_US);

        /* The peer is the one that ends up with the distance, so this side only
           learns whether the exchange completed. Logged at INFO because a
           survey that never completes is otherwise completely silent. */
        s_survey_attempts++;
        if (result.success) {
            s_survey_answers++;
        }
        ESP_LOGI(TAG, "survey anchor %u: %s (%lu answered of %lu)", peer,
                 result.success ? "ok" : "no answer",
                 (unsigned long)s_survey_answers, (unsigned long)s_survey_attempts);
        /* result.next points further down the chain; ignore it, the peer list
           says who to talk to. */
        return;
    }
}

static bool survey_due(void)
{
    if (s_peer_count == 0) {
        return false;
    }
    const int64_t now = esp_timer_get_time();
    if (now < s_next_survey_us) {
        return false;
    }
    /* spread the peers over the period so a full round takes one period */
    s_next_survey_us = now + (int64_t)ANCHOR_SURVEY_PERIOD_MS * 1000 / (int64_t)s_peer_count;
    return true;
}

/* ------------------------------------------------------------------ poll -- */

/**
 * The last anchor of the chain tells the tag to go back to blinking, every other
 * one points it at its successor.
 */
static RangeAcceptResult accept_range(void)
{
#if ANCHOR_NEXT_ADDRESS
    return DW1000NgRTLS::anchorRangeAccept(NextActivity::RANGING_CONFIRM, ANCHOR_NEXT_ADDRESS);
#else
    return DW1000NgRTLS::anchorRangeAccept(NextActivity::ACTIVITY_FINISHED, TAG_BLINK_RATE_MS);
#endif
}

static bool publish(const RangeAcceptResult &result, ranging_measure_t *out)
{
    if (!result.success) {
        return false;
    }

    out->tag_address = result.tag_address;
    /* Short addresses below RANGING_FIRST_TAG_ADDRESS belong to anchors, so a
       measurement against one of those is a self survey leg. */
    out->is_anchor = result.tag_address < RANGING_FIRST_TAG_ADDRESS;
    out->raw_range = result.range;
    out->range = filter_push(result.tag_address, result.range);
    out->rx_power = DW1000Ng::getReceivePower();
    out->fp_power = DW1000Ng::getFirstPathPower();
    /* Decawave APS006: a gap above ~6 dB between total and first path power
       means the direct path is attenuated, so the range reads long. */
    out->line_of_sight = (out->rx_power - out->fp_power) < 6.0f;
    return true;
}

bool ranging_poll(ranging_measure_t *out)
{
    if (survey_due()) {
        survey_next_peer();
        return false;
    }

#if ANCHOR_IS_MAIN
    /* The main anchor is the one tags blink at. It answers with the short
       address the tag will use for the rest of the chain. */
    if (!DW1000NgRTLS::receiveFrame()) {
        return false;
    }

    const size_t len = DW1000Ng::getReceivedDataLength();
    if (len < 10) {
        return false;
    }
    byte frame[len];
    DW1000Ng::getReceivedData(frame, len);

    if (frame[0] != BLINK) {
        /* A poll outside the blink flow comes from a peer anchor running its
           own survey. Answer it, nobody else will. */
        if (frame[9] == RANGING_TAG_POLL) {
            return publish(DW1000NgRTLS::anchorCompletePoll(frame, len, NextActivity::ACTIVITY_FINISHED,
                                                            TAG_BLINK_RATE_MS),
                           out);
        }
        ESP_LOGD(TAG, "ignored a %u byte frame, first byte 0x%02x, byte 9 0x%02x", (unsigned)len,
                 frame[0], frame[9]);
        return false;
    }

    const uint16_t address = assign_short_address(&frame[2]);
    byte short_address[2];
    DW1000NgUtils::writeValueToBytes(short_address, address, 2);

    DW1000NgRTLS::transmitRangingInitiation(&frame[2], short_address);
    DW1000NgRTLS::waitForTransmission();

    return publish(accept_range(), out);
#else
    /* Secondary anchors are handed the tag by the previous one and go straight
       into the poll exchange. */
    return publish(accept_range(), out);
#endif
}
