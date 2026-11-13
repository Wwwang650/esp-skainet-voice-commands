
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"

#include "driver/i2s_std.h"

#include "model_path.h"
#include "esp_mn_models.h"
#include "esp_mn_speech_commands.h"

#define MIC_SCK GPIO_NUM_4
#define MIC_WS  GPIO_NUM_5
#define MIC_SD  GPIO_NUM_6

#define SAMPLE_RATE 16000

static const char *TAG = "VOICE_TEST";

static i2s_chan_handle_t mic_handle = NULL;

static const esp_mn_iface_t *multinet = NULL;
static model_iface_data_t *model_data = NULL;

void app_main(void)
{
    ESP_LOGI(TAG, "Starting direct MultiNet test");

    // Load speech recognition models
    srmodel_list_t *models = esp_srmodel_init("model");

    if (models == NULL) {
        ESP_LOGE(TAG, "Failed to load models");
        return;
    }

    char *model_name = esp_srmodel_filter(
        models,
        ESP_MN_PREFIX,
        ESP_MN_ENGLISH
    );

    if (model_name == NULL) {
        ESP_LOGE(TAG, "English MultiNet model not found");
        return;
    }

    ESP_LOGI(TAG, "Using model: %s", model_name);

    multinet = esp_mn_handle_from_name(model_name);

    if (multinet == NULL) {
        ESP_LOGE(TAG, "Failed to obtain MultiNet interface");
        return;
    }

    model_data = multinet->create(model_name, 6000);

    if (model_data == NULL) {
        ESP_LOGE(TAG, "Failed to create MultiNet");
        return;
    }

    ESP_LOGI(TAG, "MultiNet initialized");

    // Register one test command
    ESP_ERROR_CHECK(
        esp_mn_commands_alloc(multinet, model_data)
    );

    ESP_ERROR_CHECK(
        esp_mn_commands_add(1, "turn on the light")
    );

    esp_mn_error_t *errors = esp_mn_commands_update();

    if (errors != NULL && errors->num > 0) {
        ESP_LOGE(TAG, "Command registration failed");
        return;
    }

    multinet->print_active_speech_commands(model_data);

    // Initialize I2S microphone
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

    // Verify model sample rate
    int model_rate = multinet->get_samp_rate(model_data);

    if (model_rate != SAMPLE_RATE) {
        ESP_LOGE(TAG,
                 "Sample rate mismatch: %d",
                 model_rate);
        return;
    }

    // Obtain required MultiNet chunk size
    int chunk_size =
        multinet->get_samp_chunksize(model_data);

    ESP_LOGI(TAG,
             "MultiNet chunk size: %d",
             chunk_size);

    if (chunk_size <= 0) {
        ESP_LOGE(TAG, "Invalid MultiNet chunk size");
        return;
    }

    int32_t *raw_audio = malloc(
        chunk_size * sizeof(int32_t)
    );

    int16_t *pcm_audio = malloc(
        chunk_size * sizeof(int16_t)
    );

    if (raw_audio == NULL || pcm_audio == NULL) {
        ESP_LOGE(TAG, "Audio buffer allocation failed");
        free(raw_audio);
        free(pcm_audio);
        return;
    }

    ESP_LOGI(TAG, "Listening for: turn on the light");

    int debug_counter = 0;

    while (1) {
        size_t bytes_read = 0;

        esp_err_t err = i2s_channel_read(
            mic_handle,
            raw_audio,
            chunk_size * sizeof(int32_t),
            &bytes_read,
            pdMS_TO_TICKS(1000)
        );

        if (err != ESP_OK ||
            bytes_read != chunk_size * sizeof(int32_t)) {
            ESP_LOGW(TAG, "Incomplete microphone read");
            continue;
        }

        int32_t peak = 0;

        for (int i = 0; i < chunk_size; i++) {

            // Same conversion as successful WAV test
            pcm_audio[i] =
                (int16_t)(raw_audio[i] >> 16);

            int32_t value = pcm_audio[i];

            if (value < 0) {
                value = -value;
            }

            if (value > peak) {
                peak = value;
            }
        }

        // Feed raw PCM directly to MultiNet
        esp_mn_state_t state =
            multinet->detect(model_data, pcm_audio);

        debug_counter++;

        if (debug_counter >= 30) {
            ESP_LOGI(TAG,
                     "Audio peak: %ld | MultiNet state: %d",
                     (long)peak,
                     (int)state);

            debug_counter = 0;
        }

        if (state == ESP_MN_STATE_DETECTED) {

            esp_mn_results_t *results =
                multinet->get_results(model_data);

            if (results != NULL && results->num > 0) {
                ESP_LOGI(TAG,
                         "COMMAND RECOGNIZED: %s (ID: %d)",
                         results->string,
                         results->command_id[0]);
            }

            multinet->clean(model_data);
        }
        else if (state == ESP_MN_STATE_TIMEOUT) {
            ESP_LOGI(TAG, "MultiNet timeout");
        }
    }
}
