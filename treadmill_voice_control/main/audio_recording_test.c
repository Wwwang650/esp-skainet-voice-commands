
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "driver/i2s_std.h"

#define MIC_SCK GPIO_NUM_4
#define MIC_WS  GPIO_NUM_5
#define MIC_SD  GPIO_NUM_6

#define SAMPLE_RATE 16000
#define RECORD_SECONDS 5
#define CHUNK_SAMPLES 512

static const char *TAG = "AUDIO_TEST";

void app_main(void)
{
    const int total_samples = SAMPLE_RATE * RECORD_SECONDS;

    // Allocate memory for the complete recording
    int16_t *recording = heap_caps_malloc(
        total_samples * sizeof(int16_t),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );

    if (recording == NULL) {
        ESP_LOGE(TAG, "PSRAM allocation failed");
        return;
    }

    i2s_chan_handle_t mic_handle = NULL;

    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(
            I2S_NUM_AUTO,
            I2S_ROLE_MASTER
        );

    ESP_ERROR_CHECK(
        i2s_new_channel(&chan_cfg, NULL, &mic_handle)
    );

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
            .din = MIC_SD
        }
    };

    std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;

    ESP_ERROR_CHECK(
        i2s_channel_init_std_mode(mic_handle, &std_cfg)
    );

    ESP_ERROR_CHECK(
        i2s_channel_enable(mic_handle)
    );

    ESP_LOGI(TAG, "Microphone initialized");
    ESP_LOGI(TAG, "Recording begins in 3 seconds");

    vTaskDelay(pdMS_TO_TICKS(3000));

    int32_t raw_audio[CHUNK_SAMPLES];
    int recorded = 0;

    ESP_LOGI(TAG, "Recording started");

    // Record audio into PSRAM
    while (recorded < total_samples) {

        int count = total_samples - recorded;

        if (count > CHUNK_SAMPLES) {
            count = CHUNK_SAMPLES;
        }

        size_t bytes_read = 0;

        esp_err_t err = i2s_channel_read(
            mic_handle,
            raw_audio,
            count * sizeof(int32_t),
            &bytes_read,
            pdMS_TO_TICKS(1000)
        );

        if (err != ESP_OK || bytes_read == 0) {
            ESP_LOGE(TAG, "Microphone read failed");
            break;
        }

        int received = bytes_read / sizeof(int32_t);

        for (int i = 0; i < received; i++) {
            recording[recorded + i] =
                (int16_t)(raw_audio[i] >> 16);
        }

        recorded += received;
    }

    // Stop microphone before transferring data
    ESP_ERROR_CHECK(
        i2s_channel_disable(mic_handle)
    );

    ESP_LOGI(TAG, "Recording finished: %d samples", recorded);
    ESP_LOGI(TAG, "Transferring audio data");

    // Mark beginning of audio data
    printf("AUDIO_BEGIN\n");

    for (int i = 0; i < recorded; i++) {
        printf("%d\n", (int)recording[i]);
    }

    // Mark end of audio data
    printf("AUDIO_END\n");
    fflush(stdout);

    ESP_LOGI(TAG, "Transfer complete");

    free(recording);
}
