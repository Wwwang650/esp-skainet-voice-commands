
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <assert.h>
#include <stdbool.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "driver/i2c_master.h"
#include <inttypes.h>



#include "esp_afe_config.h"
#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"
#include "esp_mn_models.h"
#include "esp_mn_speech_commands.h"
#include "model_path.h"
#include "driver/ledc.h"

#define SERVO_TEST_MODE 0

#define MIC_BCLK GPIO_NUM_4
#define MIC_WS   GPIO_NUM_5
#define MIC_DIN  GPIO_NUM_6
#define SERVO_FREQ_HZ 50
#define SERVO_NEUTRAL_US 1500
#define SERVO_UP_US 2500
#define SERVO_DOWN_US 500
#define SERVO_PRESS_MS 1000
#define SERVO_SETTLE_MS 1000
#define PCA_SDA GPIO_NUM_8
#define PCA_SCL GPIO_NUM_9
#define PCA_ADDRESS 0x40
#define PCA_MODE1 0x00
#define PCA_MODE2 0x01
#define PCA_PRESCALE 0xFE
#define PCA_LED0_ON_L 0x06
#define BUZZER GPIO_NUM_40
#define POWER_LED GPIO_NUM_7
#define LED_BLINK_INTERVAL_US 250000
//wake word detected
#define BUZZER_MS 150
#define BUZZER_FREQ_HZ 2000
#define BUZZER_WAKE_DUTY 512
//command recgonized
#define BUZZER_SUCCESS_FREQ_HZ 3000
#define BUZZER_SUCCESS_MS 150
#define BUZZER_SUCCESS_DUTY 512
//command timeout
#define BUZZER_TIMEOUT_DUTY 256
#define BUZZER_TIMEOUT_MS 250
#define BUZZER_TIMEOUT_FREQ_HZ 1000


static const char *TAG = "VOICE";

static i2s_chan_handle_t rx_handle;
static const esp_afe_sr_iface_t *afe_handle;
static volatile int task_flag = 0;
static volatile int wakeup_flag = 0;

static srmodel_list_t *models;

static i2c_master_bus_handle_t pca_bus;
static i2c_master_dev_handle_t pca_dev;

static esp_timer_handle_t led_timer;
static bool led_state = true;
static bool led_blinking = false;
static portMUX_TYPE led_lock = portMUX_INITIALIZER_UNLOCKED;

static void led_blink_callback(void *arg)
{
    portENTER_CRITICAL(&led_lock);

    if (led_blinking) {
        led_state = !led_state;
        gpio_set_level(POWER_LED, led_state);
    }

    portEXIT_CRITICAL(&led_lock);
}

static void power_led_init(void)
{
    gpio_reset_pin(POWER_LED);
    gpio_set_direction(POWER_LED, GPIO_MODE_OUTPUT);

    // Configure PWM for startup fade
    ledc_timer_config_t led_timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_1,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK
    };

    ESP_ERROR_CHECK(ledc_timer_config(&led_timer_cfg));

    ledc_channel_config_t led_channel_cfg = {
        .gpio_num = POWER_LED,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_1,
        .timer_sel = LEDC_TIMER_1,
        .duty = 0,
        .hpoint = 0
    };

    ESP_ERROR_CHECK(ledc_channel_config(&led_channel_cfg));

    // Gradually increase brightness
    for (int step = 0; step <= 100; step++) {

    float progress = step / 100.0f;

    uint32_t duty = (uint32_t)(
        1023.0f * powf(progress, 2.5f)
    );

    ESP_ERROR_CHECK(ledc_set_duty(
        LEDC_LOW_SPEED_MODE,
        LEDC_CHANNEL_1,
        duty
    ));

    ESP_ERROR_CHECK(ledc_update_duty(
        LEDC_LOW_SPEED_MODE,
        LEDC_CHANNEL_1
    ));

    vTaskDelay(pdMS_TO_TICKS(40));
}

    // Stop PWM and return to normal GPIO control
    ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 1);

    gpio_reset_pin(POWER_LED);
    gpio_set_direction(POWER_LED, GPIO_MODE_OUTPUT);
    gpio_set_level(POWER_LED, 1);

    // Initialize existing blinking timer
    const esp_timer_create_args_t led_timer_args = {
        .callback = led_blink_callback,
        .name = "led_blink"
    };

    ESP_ERROR_CHECK(
        esp_timer_create(&led_timer_args, &led_timer)
    );
}

static void led_blink_start(void)
{
    portENTER_CRITICAL(&led_lock);
    led_blinking = true;
    portEXIT_CRITICAL(&led_lock);

    if (!esp_timer_is_active(led_timer)) {
        ESP_ERROR_CHECK(
            esp_timer_start_periodic(
                led_timer, LED_BLINK_INTERVAL_US
            )
        );
    }
}

static void led_blink_stop(void)
{
    portENTER_CRITICAL(&led_lock);

    led_blinking = false;
    led_state = true;
    gpio_set_level(POWER_LED, 1);

    portEXIT_CRITICAL(&led_lock);

    if (esp_timer_is_active(led_timer)) {
        ESP_ERROR_CHECK(esp_timer_stop(led_timer));
    }
}


static void pca_write(uint8_t reg, uint8_t value)
    {
    uint8_t data[] = {reg, value};
    ESP_ERROR_CHECK(i2c_master_transmit(pca_dev, data, sizeof(data), 100));
}

static void servo_set_pulse(uint8_t channel, uint32_t pulse_us)
{
    if (pulse_us < 500) pulse_us = 500;
    if (pulse_us > 2500) pulse_us = 2500;
    uint32_t count = (pulse_us * SERVO_FREQ_HZ * 4096U + 500000U) / 1000000U;
    uint8_t data[] = {
        PCA_LED0_ON_L + 4 * channel,
        0, 0, count & 0xFF, (count >> 8) & 0x0F
    };
    ESP_ERROR_CHECK(i2c_master_transmit(pca_dev, data, sizeof(data), 100));
}

static void servo_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PCA_SDA,
        .scl_io_num = PCA_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &pca_bus));
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PCA_ADDRESS,
        .scl_speed_hz = 100000
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(pca_bus, &dev_cfg, &pca_dev));
    // Sleep before changing the prescaler; enable register auto-increment.
    pca_write(PCA_MODE1, 0x30);
    pca_write(PCA_MODE2, 0x04);
    pca_write(PCA_PRESCALE, 121); // Nominal 50 Hz with 25 MHz oscillator
    pca_write(PCA_MODE1, 0x20);
    vTaskDelay(pdMS_TO_TICKS(10) + 1);
    for (uint8_t i = 0; i < 3; i++) {
        servo_set_pulse(i, SERVO_NEUTRAL_US);
    }
    ESP_LOGI(TAG, "PCA9685 servo channels initialized");
}

// Non-blocking buzzer timing: the detection task keeps fetching audio.
static esp_timer_handle_t buzzer_timer;
static void buzzer_off(void *arg)
{
    (void)arg;

    ESP_ERROR_CHECK(ledc_set_duty(
        LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0
    ));

    ESP_ERROR_CHECK(ledc_update_duty(
        LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0
    ));
}

static void buzzer_beep(uint32_t frequency,
                        uint32_t duty,
                        uint32_t duration_ms)
{
    ESP_LOGI(TAG, "BUZZER: Frequency=%lu, Duty=%lu, Duration=%lu",
         (unsigned long)frequency,
         (unsigned long)duty,
         (unsigned long)duration_ms);

    if (esp_timer_is_active(buzzer_timer)) {
        ESP_ERROR_CHECK(esp_timer_stop(buzzer_timer));
    }

    ESP_ERROR_CHECK(ledc_set_freq(
        LEDC_LOW_SPEED_MODE,
        LEDC_TIMER_0,
        frequency
    ));

    ESP_ERROR_CHECK(ledc_set_duty(
        LEDC_LOW_SPEED_MODE,
        LEDC_CHANNEL_0,
        duty
    ));

    ESP_ERROR_CHECK(ledc_update_duty(
        LEDC_LOW_SPEED_MODE,
        LEDC_CHANNEL_0
    ));

    ESP_ERROR_CHECK(esp_timer_start_once(
        buzzer_timer,
        duration_ms * 1000ULL
    ));
}

static void buzzer_init(void)
{
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz = BUZZER_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };

    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    ledc_channel_config_t channel = {
        .gpio_num = BUZZER,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0
    };

    ESP_ERROR_CHECK(ledc_channel_config(&channel));

    const esp_timer_create_args_t buzzer_timer_args = {
        .callback = buzzer_off,
        .name = "buzzer_timer"
    };

    ESP_ERROR_CHECK(esp_timer_create(
        &buzzer_timer_args, &buzzer_timer
    ));

    ESP_LOGI(TAG, "Buzzer initialized");
}

static TaskHandle_t servo_task_handle = NULL;

static int64_t wake_time = 0;

static void servo_Task(void *arg)
{
    while (1) {
        uint32_t command_id = 0;

        // Wait for a recognized command
        xTaskNotifyWait(
            0,
            UINT32_MAX,
            &command_id,
            portMAX_DELAY
        );
        
        uint8_t channel;
        uint32_t pulse_us;

        switch(command_id) {
            case 1: // start
                channel = 0;
                pulse_us = SERVO_UP_US;
                break;
            case 2: // stop
                channel = 0;
                pulse_us = SERVO_DOWN_US;
                break;
            case 3: // speed up
                channel = 1;
                pulse_us = SERVO_UP_US;
                break;
            case 4: // speed down
                channel = 1;
                pulse_us = SERVO_DOWN_US;
                break;
            case 5: // incline up
                channel = 2;
                pulse_us = SERVO_UP_US;
                break;
            case 6: // incline down
                channel = 2;
                pulse_us = SERVO_DOWN_US;
                break;
            default:
                ESP_LOGW(TAG, "Unknown command ID: %lu",
                (unsigned long)command_id);
                continue;
        }

        servo_set_pulse(channel, pulse_us);

        ESP_LOGI(TAG, "Servo command ID: %lu | Pulse: %u us",
            (unsigned long)command_id, pulse_us);

        vTaskDelay(pdMS_TO_TICKS(SERVO_PRESS_MS));

        servo_set_pulse(channel, SERVO_NEUTRAL_US);

        vTaskDelay(pdMS_TO_TICKS(SERVO_SETTLE_MS));
       
        
    }
}

static void microphone_init(void)
{
    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);

    ESP_ERROR_CHECK(i2s_new_channel(
        &chan_cfg, NULL, &rx_handle
    ));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(16000),

        .slot_cfg =
            I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_32BIT,
                I2S_SLOT_MODE_MONO
            ),

        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = MIC_BCLK,
            .ws = MIC_WS,
            .dout = I2S_GPIO_UNUSED,
            .din = MIC_DIN,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false
            }
        }
    };

    std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(
        rx_handle, &std_cfg
    ));

    ESP_ERROR_CHECK(i2s_channel_enable(rx_handle));

    ESP_LOGI(TAG, "INMP441 microphone initialized");
}

static void feed_Task(void *arg)
{
    esp_afe_sr_data_t *afe_data = arg;

    int chunk_size =
        afe_handle->get_feed_chunksize(afe_data);

    int channels =
        afe_handle->get_feed_channel_num(afe_data);

    ESP_LOGI(TAG, "AFE feed chunk: %d", chunk_size);
    ESP_LOGI(TAG, "AFE channels: %d", channels);

    if (channels != 1) {
        ESP_LOGE(TAG, "Expected one microphone channel");
        vTaskDelete(NULL);
        return;
    }

    int32_t *raw_audio =
        malloc(chunk_size * sizeof(int32_t));

    int16_t *pcm_audio =
        malloc(chunk_size * sizeof(int16_t));

    assert(raw_audio && pcm_audio);

    while (task_flag) {
        size_t bytes_read = 0;

        esp_err_t err = i2s_channel_read(
            rx_handle,
            raw_audio,
            chunk_size * sizeof(int32_t),
            &bytes_read,
            portMAX_DELAY
        );

        if (err != ESP_OK) {
            ESP_LOGE(TAG, "I2S read failed");
            continue;
        }

        if (bytes_read != chunk_size * sizeof(int32_t)) {
            continue;
        }

        for (int i = 0; i < chunk_size; i++) {
            pcm_audio[i] = (int16_t)(raw_audio[i] >> 16);
        }

        afe_handle->feed(afe_data, pcm_audio);
    }

    free(raw_audio);
    free(pcm_audio);
    vTaskDelete(NULL);
}

static void detect_Task(void *arg)
{
    esp_afe_sr_data_t *afe_data = arg;

    char *mn_name = esp_srmodel_filter(
        models, ESP_MN_PREFIX, ESP_MN_ENGLISH
    );

    if (!mn_name) {
        ESP_LOGE(TAG, "English MultiNet model missing");
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "MultiNet: %s", mn_name);

    esp_mn_iface_t *multinet =
        esp_mn_handle_from_name(mn_name);

    model_iface_data_t *model_data =
        multinet->create(mn_name, 6000);

    assert(model_data);

    ESP_ERROR_CHECK(
        esp_mn_commands_alloc(multinet, model_data)
    );

    ESP_ERROR_CHECK(esp_mn_commands_clear());

    ESP_ERROR_CHECK(esp_mn_commands_add(1, "STnRT"));
    ESP_ERROR_CHECK(esp_mn_commands_add(2, "STnP"));
    ESP_ERROR_CHECK(esp_mn_commands_add(3, "SPmD cP"));
    ESP_ERROR_CHECK(esp_mn_commands_add(4, "SPmD DtN"));
    ESP_ERROR_CHECK(esp_mn_commands_add(5, "gNKLiN cP"));
    ESP_ERROR_CHECK(esp_mn_commands_add(6, "gNKLiN DtN"));

    esp_mn_error_t *cmd_errors =
        esp_mn_commands_update();

    if (cmd_errors != NULL) {
        for (int i = 0; i < cmd_errors->num; i++) {
            ESP_LOGE(
                TAG,
                "Invalid command ID: %d",
                cmd_errors->phrases[i]->command_id
            );
        }
    }

    int mn_chunk =
        multinet->get_samp_chunksize(model_data);

    int afe_chunk =
        afe_handle->get_fetch_chunksize(afe_data);

    ESP_LOGI(TAG, "MultiNet chunk: %d", mn_chunk);
    ESP_LOGI(TAG, "AFE fetch chunk: %d", afe_chunk);

    assert(mn_chunk == afe_chunk);

    multinet->print_active_speech_commands(model_data);

    ESP_LOGI(TAG, "Waiting for wake word");
    while (task_flag) {
        afe_fetch_result_t *res =
            afe_handle->fetch(afe_data);

        if (!res || res->ret_value == ESP_FAIL) {
            ESP_LOGE(TAG, "AFE fetch failed");
            break;
        }

        if (res->wakeup_state == WAKENET_DETECTED && !wakeup_flag) {
            wake_time = esp_timer_get_time();

            ESP_LOGI(TAG, "WAKEWORD DETECTED");
            multinet->clean(model_data);
            wakeup_flag = 1;

            buzzer_beep(
                BUZZER_FREQ_HZ,
                BUZZER_WAKE_DUTY,
                BUZZER_MS
            );

            led_blink_start();

            afe_handle->disable_wakenet(afe_data);
            ESP_LOGI(TAG, "Waiting for command...");
        }


        if (!wakeup_flag) {
            continue;
        }

esp_mn_state_t state =
    multinet->detect(model_data, res->data);
                if (state == ESP_MN_STATE_DETECTED) {
                    led_blink_stop();
                    int64_t detect_time = esp_timer_get_time();
            esp_mn_results_t *result =
                multinet->get_results(model_data);

            if (result != NULL && result->num > 0) {
                int best_index = 0;

                for (int i = 1; i < result->num; i++) {
                    if (result->prob[i] > result->prob[best_index]) {
                        best_index = i;
                    }
                }

                int id = result->command_id[best_index];
                float confidence = result->prob[best_index];
                float response_time_ms = (detect_time - wake_time) / 1000.0f;

                const char *name = "UNKNOWN";

                switch (id) {
                    case 1: name = "start"; break;
                    case 2: name = "stop"; break;
                    case 3: name = "speed up"; break;
                    case 4: name = "speed down"; break;
                    case 5: name = "incline up"; break;
                    case 6: name = "incline down"; break;
                }

                ESP_LOGI(
                    TAG,
                    "RECOGNIZED: %s | ID: %d | CONFIDENCE: %.3f | WAKE-TO-RECOGNITION: %.1f ms",
                    name,
                    id,
                    confidence,
                    response_time_ms
                );
               if (id >= 1 && id <= 6) {

                #if !SERVO_TEST_MODE
                    if (servo_task_handle != NULL) {
                        xTaskNotify(
                            servo_task_handle,
                            id,
                            eSetValueWithOverwrite
                        );

                        buzzer_beep(
                            BUZZER_SUCCESS_FREQ_HZ,
                            BUZZER_SUCCESS_DUTY,
                            BUZZER_SUCCESS_MS
                        );
}
#else
    buzzer_beep(
        BUZZER_SUCCESS_FREQ_HZ,
        BUZZER_SUCCESS_DUTY,
        BUZZER_SUCCESS_MS
    );
#endif
}           
}

            // Return to wake-word detection
        

            multinet->clean(model_data);
            afe_handle->enable_wakenet(afe_data);
            wakeup_flag = 0;

            ESP_LOGI(TAG, "Waiting for wake word");
        }
       if (state == ESP_MN_STATE_TIMEOUT) {
    ESP_LOGI(TAG, "Command timeout");

    led_blink_stop();

    buzzer_beep(
        BUZZER_TIMEOUT_FREQ_HZ,
        BUZZER_TIMEOUT_DUTY,
        BUZZER_TIMEOUT_MS
    );
    multinet->clean(model_data);
    afe_handle->enable_wakenet(afe_data);
    wakeup_flag = 0;

    ESP_LOGI(TAG, "Waiting for wake word");
}
    }

    multinet->destroy(model_data);
    vTaskDelete(NULL);
}

void app_main(void)
{ 

    power_led_init();

    ESP_LOGI(TAG, "Starting voice recognition");

    models = esp_srmodel_init("model");
    assert(models);

    char *wn_name = esp_srmodel_filter(
        models, ESP_WN_PREFIX, NULL
    );

    if (!wn_name) {
        ESP_LOGE(
            TAG,
            "No WakeNet model found in model partition"
        );
        return;
    }

    ESP_LOGI(TAG, "WakeNet model: %s", wn_name);

    afe_config_t *config = afe_config_init(
        "M",
        models,
        AFE_TYPE_SR,
        AFE_MODE_LOW_COST
    );

    config->aec_init = false;
    config->se_init = false;
    config->wakenet_init = true;
    config->vad_init = true;
    config->agc_init = true;
    config->ns_init = false;

    afe_handle = esp_afe_handle_from_config(config);

    esp_afe_sr_data_t *afe_data =
        afe_handle->create_from_config(config);
    
    afe_config_free(config);

    assert(afe_data);

    microphone_init();
    #if !SERVO_TEST_MODE
    servo_init();
    #endif
    buzzer_init();

    #if !SERVO_TEST_MODE
    BaseType_t servo_created = xTaskCreate(
        servo_Task,
        "servo",
        2048,
        NULL,
        3,
        &servo_task_handle
    );
    assert(servo_created == pdPASS);
    #endif

    task_flag = 1;

    xTaskCreatePinnedToCore(
        detect_Task,
        "detect",
        8192,
        afe_data,
        5,
        NULL,
        1
    );

    xTaskCreatePinnedToCore(
        feed_Task,
        "feed",
        8192,
        afe_data,
        5,
        NULL,
        0
    );
}