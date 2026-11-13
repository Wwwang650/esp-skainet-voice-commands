
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"

#include "driver/i2s_std.h"

#include "model_path.h"
#include "esp_afe_config.h"
#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"

#define SAMPLE_RATE 16000

static const char *TAG = "AFE_TEST";

static i2s_chan_handle_t mic_handle = NULL;

static const esp_afe_sr_iface_t *afe = NULL;
static esp_afe_sr_data_t *afe_data = NULL;

static void microphone_task(void *arg)
{
    int chunk = afe->get_feed_chunksize(afe_data);

    int32_t *raw = malloc(chunk * sizeof(int32_t));
    int16_t *pcm = malloc(chunk * sizeof(int16_t));

    if (!raw || !pcm) {
        ESP_LOGE(TAG, "Buffer allocation failed");
        free(raw);
        free(pcm);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Microphone task started");

    while (1) {
        size_t bytes_read = 0;

        esp_err_t err = i2s_channel_read(
            mic_handle,
            raw,
            chunk * sizeof(int32_t),
            &bytes_read,
            pdMS_TO_TICKS(1000)
        );

        if (err != ESP_OK ||
            bytes_read != chunk * sizeof(int32_t)) {
            continue;
        }

        for (int i = 0; i < chunk; i++) {
            pcm[i] = (int16_t)(raw[i] >> 16);
        }

        afe->feed(afe_data, pcm);
    }
}

static void vad_task(void *arg)
{
    ESP_LOGI(TAG, "VAD diagnostic task started");

    int last_state = -1;

    while (1) {
        afe_fetch_result_t *result =
            afe->fetch(afe_data);

        if (result == NULL) {
            ESP_LOGE(TAG, "AFE fetch failed");
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        int state = result->vad_state;

        if (state != last_state) {
            if (state == VAD_SPEECH) {
                ESP_LOGI(TAG, "VAD: SPEECH DETECTED");
            } else {
                ESP_LOGI(TAG, "VAD: SILENCE");
            }

            last_state = state;
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting AFE speech detection test");

    srmodel_list_t *models =
        esp_srmodel_init("model");

    if (models == NULL) {
        ESP_LOGE(TAG, "Failed to load models");
        return;
    }

    afe_config_t *config = afe_config_init(
        "M",
        models,
        AFE_TYPE_SR,
        AFE_MODE_HIGH_PERF
    );

    config->aec_init = false;
    config->se_init = false;
    config->wakenet_init = false;
    config->vad_init = true;
    config->agc_init = true;

    afe = esp_afe_handle_from_config(config);

    if (afe == NULL) {
        ESP_LOGE(TAG, "Failed to obtain AFE interface");
        return;
    }

    afe_data = afe->create_from_config(config);

    if (afe_data == NULL) {
        ESP_LOGE(TAG, "Failed to create AFE");
        return;
    }

    afe_config_free(config);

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
            .bclk = GPIO_NUM_4,
            .ws = GPIO_NUM_5,
            .dout = I2S_GPIO_UNUSED,
            .din = GPIO_NUM_6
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

    ESP_LOGI(TAG, "Feed chunk: %d",
             afe->get_feed_chunksize(afe_data));

    ESP_LOGI(TAG, "Fetch chunk: %d",
             afe->get_fetch_chunksize(afe_data));

    xTaskCreatePinnedToCore(
        microphone_task,
        "microphone_task",
        8192,
        NULL,
        5,
        NULL,
        0
    );

    xTaskCreatePinnedToCore(
        vad_task,
        "vad_task",
        8192,
        NULL,
        4,
        NULL,
        1
    );
}
