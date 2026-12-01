#include "led.h"

#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"

#include "pins.h"

static const uint32_t RMT_RESOLUTION_HZ = 10 * 1000 * 1000;
static const uint32_t LATCH_US = 80;

static rmt_channel_handle_t s_channel;
static rmt_encoder_handle_t s_encoder;

void led_init(void) {
    rmt_tx_channel_config_t channel = {};
    channel.gpio_num = (gpio_num_t)PIN_LED;
    channel.clk_src = RMT_CLK_SRC_DEFAULT;
    channel.resolution_hz = RMT_RESOLUTION_HZ;
    channel.mem_block_symbols = 64;
    channel.trans_queue_depth = 4;
    ESP_ERROR_CHECK(rmt_new_tx_channel(&channel, &s_channel));

    rmt_bytes_encoder_config_t encoder = {};
    encoder.bit0.level0 = 1;
    encoder.bit0.duration0 = 3;
    encoder.bit0.level1 = 0;
    encoder.bit0.duration1 = 9;
    encoder.bit1.level0 = 1;
    encoder.bit1.duration0 = 9;
    encoder.bit1.level1 = 0;
    encoder.bit1.duration1 = 3;
    encoder.flags.msb_first = 1;
    ESP_ERROR_CHECK(rmt_new_bytes_encoder(&encoder, &s_encoder));
    ESP_ERROR_CHECK(rmt_enable(s_channel));

    led_set(0, 0, 0);
}

void led_set(uint8_t red, uint8_t green, uint8_t blue) {
    const uint8_t grb[3] = {green, red, blue};
    rmt_transmit_config_t transmit = {};
    if (rmt_transmit(s_channel, s_encoder, grb, sizeof(grb), &transmit) != ESP_OK) {
        return;
    }
    rmt_tx_wait_all_done(s_channel, portMAX_DELAY);
    esp_rom_delay_us(LATCH_US);
}
