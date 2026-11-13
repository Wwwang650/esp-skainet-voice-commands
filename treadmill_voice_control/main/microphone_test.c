
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <limits.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "driver/i2s_std.h"

#define MIC_SCK GPIO_NUM_4
#define MIC_WS  GPIO_NUM_5
#define MIC_SD  GPIO_NUM_6

#define SAMPLE_RATE 16000
#define BUFFER_SIZE 512

void app_main(void)
{
    i2s_chan_handle_t rx_handle = NULL;

    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(
            I2S_NUM_AUTO,
            I2S_ROLE_MASTER
        );

    ESP_ERROR_CHECK(i2s_new_channel(
        &chan_cfg, NULL, &rx_handle
    ));

    i2s_std_config_t std_cfg = {
        .clk_cfg =
            I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),

        .slot_cfg =
            I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_32BIT,
                I2S_SLOT_MODE_MONO
            ),

        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = MIC_SCK,
            .ws = MIC_WS,
            .dout = I2S_GPIO_UNUSED,
            .din = MIC_SD,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false
            }
        }
    };

    // L/R connected to GND selects left channel
    std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;

    ESP_ERROR_CHECK(
        i2s_channel_init_std_mode(rx_handle, &std_cfg)
    );

    ESP_ERROR_CHECK(i2s_channel_enable(rx_handle));

    int32_t samples[BUFFER_SIZE];
    size_t bytes_read = 0;

    printf("INMP441 microphone test started!\n");

    while (1) {
        esp_err_t result = i2s_channel_read(
            rx_handle,
            samples,
            sizeof(samples),
            &bytes_read,
            pdMS_TO_TICKS(1000)
        );

        if (result == ESP_OK && bytes_read > 0) {
            int count = bytes_read / sizeof(int32_t);
            int32_t peak = 0;

            for (int i = 0; i < count; i++) {
                // INMP441 provides 24-bit audio
                // inside a 32-bit sample
                int32_t sample = samples[i] >> 8;

                int32_t magnitude =
                    sample == INT32_MIN
                    ? INT32_MAX
                    : abs(sample);

                if (magnitude > peak) {
                    peak = magnitude;
                }
            }

            printf("Audio level: %ld\n", (long)peak);
        } else {
            printf("Microphone read failed\n");
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}
