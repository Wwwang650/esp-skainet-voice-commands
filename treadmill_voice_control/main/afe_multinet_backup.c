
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

#include "esp_afe_config.h"
#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"

#define SAMPLE_RATE 16000

#define MIC_SCK GPIO_NUM_4
#define MIC_WS  GPIO_NUM_5
#define MIC_SD  GPIO_NUM_6

static const char *TAG = "VOICE_RECOGNITION";

static i2s_chan_handle_t mic_handle = NULL;

static const esp_afe_sr_iface_t *afe = NULL;
static esp_afe_sr_data_t *afe_data = NULL;

static const esp_mn_iface_t *multinet = NULL;
static model_iface_data_t *model_data = NULL;

// --------------------------------------------------
// MICROPHONE TASK
// --------------------------------------------------

static void microphone_task(void *arg)
{
    int chunk = afe->get_feed_chunksize(afe_data);

    int32_t *raw = malloc(chunk * sizeof(int32_t));
    int16_t *pcm = malloc(chunk * sizeof(int16_t));

    if (raw == NULL || pcm == NULL) {
        ESP_LOGE(TAG, "Microphone buffer allocation failed");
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
            ESP_LOGW(TAG, "Microphone read incomplete");
            continue;
        }

        for (int i = 0; i < chunk; i++) {
            pcm[i] = (int16_t)(raw[i] >> 16);
        }

        afe->feed(afe_data, pcm);
    }
}

// --------------------------------------------------
// SPEECH RECOGNITION TASK
// --------------------------------------------------

static void recognition_task(void *arg)
{
    int mn_chunk =
        multinet->get_samp_chunksize(model_data);

    int afe_chunk =
        afe->get_fetch_chunksize(afe_data);

    ESP_LOGI(TAG, "MultiNet chunk size: %d", mn_chunk);
    ESP_LOGI(TAG, "AFE fetch chunk size: %d", afe_chunk);

    if (mn_chunk != afe_chunk) {
        ESP_LOGE(TAG, "Audio chunk sizes do not match");
        vTaskDelete(NULL);
        return;
    }

    int previous_vad_state = -1;
    int debug_counter = 0;

    ESP_LOGI(TAG, "Listening for: turn on the light");

    while (1) {
        afe_fetch_result_t *result =
            afe->fetch(afe_data);

        if (result == NULL) {
            ESP_LOGW(TAG, "AFE fetch returned NULL");
            continue;
        }

        if (result->data == NULL ||
            result->data_size !=
                mn_chunk * sizeof(int16_t)) {
            ESP_LOGW(TAG, "Invalid AFE audio data");
            continue;
        }

        // Monitor speech detection
        int vad_state = result->vad_state;

        if (vad_state != previous_vad_state) {
            if (vad_state == VAD_SPEECH) {
                ESP_LOGI(TAG, "VAD: SPEECH DETECTED");
            } else {
                ESP_LOGI(TAG, "VAD: SILENCE");
            }

            previous_vad_state = vad_state;
        }

        // Pass AFE output to MultiNet
        esp_mn_state_t state =
            multinet->detect(model_data, result->data);

        debug_counter++;

        if (debug_counter >= 30) {
            ESP_LOGI(TAG,
                     "MultiNet state: %d",
                     (int)state);
            debug_counter = 0;
        }

        // Recognized command
        if (state == ESP_MN_STATE_DETECTED) {

            esp_mn_results_t *results =
                multinet->get_results(model_data);

            if (results != NULL && results->num > 0) {
                ESP_LOGI(TAG, "========================");
                ESP_LOGI(TAG, "COMMAND RECOGNIZED!");
                ESP_LOGI(TAG, "Command: %s",
                         results->string);
                ESP_LOGI(TAG, "Command ID: %d",
                         results->command_id[0]);
                ESP_LOGI(TAG, "========================");
            }

            multinet->clean(model_data);
        }
        else if (state == ESP_MN_STATE_TIMEOUT) {
            ESP_LOGI(TAG, "MultiNet timeout");
        }
    }
}

// --------------------------------------------------
// MAIN
// --------------------------------------------------

void app_main(void)
{
    ESP_LOGI(TAG, "Starting voice recognition");

    // Load models
    srmodel_list_t *models =
        esp_srmodel_init("model");

    if (models == NULL) {
        ESP_LOGE(TAG, "Model loading failed");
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
        ESP_LOGE(TAG, "MultiNet interface failed");
        return;
    }

    model_data = multinet->create(model_name, 6000);

    if (model_data == NULL) {
        ESP_LOGE(TAG, "MultiNet creation failed");
        return;
    }

    // Register test command
    ESP_ERROR_CHECK(
        esp_mn_commands_alloc(multinet, model_data)
    );

    ESP_ERROR_CHECK(
        esp_mn_commands_add(
            1,
            "turn on the light"
        )
    );

    esp_mn_error_t *errors =
        esp_mn_commands_update();

    if (errors != NULL && errors->num > 0) {
        ESP_LOGE(TAG, "Command registration failed");
        return;
    }

    multinet->print_active_speech_commands(model_data);

    ESP_LOGI(TAG, "MultiNet initialized");

    // Configure AFE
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
        ESP_LOGE(TAG, "AFE interface failed");
        return;
    }

    afe_data = afe->create_from_config(config);

    if (afe_data == NULL) {
        ESP_LOGE(TAG, "AFE creation failed");
        return;
    }

    afe_config_free(config);

    // Initialize microphone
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
        i2s_channel_init_std_mode(
            mic_handle,
            &std_cfg
        )
    );

    ESP_ERROR_CHECK(
        i2s_channel_enable(mic_handle)
    );

    ESP_LOGI(TAG, "Microphone initialized");

    // Start tasks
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
        recognition_task,
        "recognition_task",
        8192,
        NULL,
        4,
        NULL,
        1
    );

    ESP_LOGI(TAG, "System ready");
}
