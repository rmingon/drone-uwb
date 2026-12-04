#include "i2c_bus.h"

#include "esp_err.h"

#include "pins.h"

static i2c_master_bus_handle_t s_bus;

i2c_master_bus_handle_t i2c_bus(void) {
    if (s_bus == nullptr) {
        i2c_master_bus_config_t bus = {};
        bus.i2c_port = I2C_NUM_0;
        bus.sda_io_num = (gpio_num_t)PIN_I2C_SDA;
        bus.scl_io_num = (gpio_num_t)PIN_I2C_SCL;
        bus.clk_source = I2C_CLK_SRC_DEFAULT;
        bus.glitch_ignore_cnt = 7;
        bus.flags.enable_internal_pullup = true;
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus, &s_bus));
    }
    return s_bus;
}
