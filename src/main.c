#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/adc.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include <stdint.h>

static const char *TAG = "main";

/* Sampling configuration */
#define SAMPLE_COUNT 1000
#define SAMPLE_FREQ_HZ 10000
#define PERIOD_US (1000000LL / SAMPLE_FREQ_HZ)

static uint16_t samples_L[SAMPLE_COUNT];
static uint16_t samples_R[SAMPLE_COUNT];
static volatile int sample_index = 0;
static esp_timer_handle_t sampling_timer = NULL;
static SemaphoreHandle_t done_sem = NULL;

/* Timer callback - perform ADC read and store sample */
static void sampling_timer_cb(void *arg)
{
    if (sample_index < SAMPLE_COUNT) {
        samples_L[sample_index] = (uint16_t)adc1_get_raw(ADC1_CHANNEL_3);
        samples_R[sample_index] = (uint16_t)adc1_get_raw(ADC1_CHANNEL_0);
        sample_index++;
        if (sample_index >= SAMPLE_COUNT) {
            /* Stop periodic timer and notify main task */
            esp_timer_stop(sampling_timer);
            ESP_LOGI(TAG, "Sampling complete (%d samples_L, %d samples_R)", SAMPLE_COUNT, SAMPLE_COUNT);
            xSemaphoreGive(done_sem);
        }
    }
}

void app_main(void)
{
    /* Print once so output appears in the serial monitor */
    ESP_LOGI(TAG, "Hello, world!");

    /* Configure ADC1 channels (GPIO36 = ADC1_CHANNEL_0, GPIO39 = ADC1_CHANNEL_3) */
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(ADC1_CHANNEL_0, ADC_ATTEN_DB_11);
    adc1_config_channel_atten(ADC1_CHANNEL_3, ADC_ATTEN_DB_11);

    /* Create completion semaphore */
    done_sem = xSemaphoreCreateBinary();
    if (done_sem == NULL) {
        ESP_LOGE(TAG, "Failed to create semaphore");
        return;
    }

    /* Timer callback will perform ADC reads */
    esp_timer_create_args_t timer_args = {
        .callback = &sampling_timer_cb,
        .arg = NULL,
        .name = "adc_sampler",
    };

    esp_err_t err = esp_timer_create(&timer_args, &sampling_timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create timer: %s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "Starting sampling at %d Hz (period %lldus)", SAMPLE_FREQ_HZ, PERIOD_US);
    err = esp_timer_start_periodic(sampling_timer, PERIOD_US);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start timer: %s", esp_err_to_name(err));
        return;
    }

    /* Wait until buffer is full */
    if (xSemaphoreTake(done_sem, portMAX_DELAY) == pdTRUE) {
        for (int i = 0; i < SAMPLE_COUNT; ++i) {
            printf(">L:%u,R:%u\n", samples_L[i], samples_R[i]);
        }
    }

    /* Keep the task alive */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}