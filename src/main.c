#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/adc.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include <stdint.h>
#include <math.h>

static const char *TAG = "main";

/* Sampling configuration */
#define SAMPLE_COUNT 100
#define SAMPLE_FREQ_HZ 10000
#define PERIOD_US (1000000LL / SAMPLE_FREQ_HZ)
#define SOUND_SPEED_M_S 345.0f
#define MIC_DISTANCE_M 0.148f  // Distance between microphones in meters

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
            xSemaphoreGive(done_sem);
        }
    }
}

void app_main(void)
{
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


    while (1) {
        sample_index = 0;
        err = esp_timer_start_periodic(sampling_timer, PERIOD_US);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to start timer: %s", esp_err_to_name(err));
            break;
        }

        /* Wait until buffer is full */
        if (xSemaphoreTake(done_sem, portMAX_DELAY) == pdTRUE) {
            /* Print a few sample pairs for quick inspection */
            // for (int i = 0; i < SAMPLE_COUNT; ++i) {
            //     printf(">L:%u,R:%u\n", samples_L[i], samples_R[i]);
            // }

            #define MAX_SHIFT 10
            #define CORR_LEN (2 * MAX_SHIFT + 1)
            float cross_corr[CORR_LEN] = {0};

            for (int shift = -MAX_SHIFT; shift <= MAX_SHIFT; ++shift) {
                int idx = shift + MAX_SHIFT;

                float sum = 0.0f;
                int count = 0;
                for (int i = MAX_SHIFT; i < SAMPLE_COUNT - MAX_SHIFT; ++i) {
                    int j = i + shift;
                    if (j >= 0 && j < SAMPLE_COUNT) {
                        sum += ((float)samples_L[j]) * ((float)samples_R[i]);
                        count++;
                    }
                }
                cross_corr[idx] = (count > 0) ? (sum / count) : 0.0f;
            }

            // // Print cross correlation results
            // printf("Cross correlation:\n");
            // for (int i = 0; i < CORR_LEN; ++i) {
            //     printf("shift %2d: %f\n", i - MAX_SHIFT, cross_corr[i]);
            // }

            int max_idx = 0;
            float max_corr = cross_corr[0];
            for (int i = 1; i < CORR_LEN; ++i) {
                if (cross_corr[i] > max_corr) {
                    max_corr = cross_corr[i];
                    max_idx = i;
                }
            }
            int best_shift = max_idx - MAX_SHIFT;
            // printf("Maximum correlation at shift %d (value: %f)\n", best_shift, max_corr);

            float time_diff_us = ((float)best_shift) * PERIOD_US;
            float angle = asinf((time_diff_us * 1e-6f * SOUND_SPEED_M_S) / MIC_DISTANCE_M) * (180.0f / M_PI);
            printf("Estimated angle: %.2f degrees\n", angle);
        }

        // vTaskDelay(pdMS_TO_TICKS(500)); // Wait before next sampling round
    }

    /* Keep the task alive */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}