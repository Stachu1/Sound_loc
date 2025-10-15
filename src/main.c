#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "esp_adc/adc_continuous.h"
#include "esp_heap_caps.h"
#include "soc/soc_caps.h"


static const char *TAG = "main";

#define SAMPLE_COUNT 1000
#define SAMPLE_FREQ_HZ 200000
#define PERIOD_US 6             // Goit it experimentally by checking with the function generator (about 166kHz)
#define SOUND_SPEED_M_S 345.0f
#define MIC_DISTANCE_M 0.148f  // Distance between microphones in meters
#define MAX_SHIFT 40
#define CORR_LEN (2 * MAX_SHIFT + 1)
#define ADC_BUFF_SIZE 4096

static uint16_t samples_L[SAMPLE_COUNT];
static uint16_t samples_R[SAMPLE_COUNT];
static uint8_t *buff;



static esp_err_t init_adc(adc_continuous_handle_t *handle)
{
    adc_digi_pattern_config_t pattern[2];
    memset(pattern, 0, sizeof(pattern));
    pattern[0].atten = ADC_ATTEN_DB_12;
    pattern[0].channel = ADC_CHANNEL_3; // left
    pattern[0].unit = ADC_UNIT_1;
    pattern[0].bit_width = ADC_BITWIDTH_12;

    pattern[1].atten = ADC_ATTEN_DB_12;
    pattern[1].channel = ADC_CHANNEL_0; // right
    pattern[1].unit = ADC_UNIT_1;
    pattern[1].bit_width = ADC_BITWIDTH_12;

    // create handle config
    adc_continuous_handle_cfg_t hdl_cfg = {
        .max_store_buf_size = 16384,
        .conv_frame_size = 8192,
        .flags = { .flush_pool = 0 },
    };

    esp_err_t ret = adc_continuous_new_handle(&hdl_cfg, handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "adc_continuous_new_handle failed: %s", esp_err_to_name(ret));
        return ret;
    }

    // configure continuous sampling (pattern, freq, mode, format)
    adc_continuous_config_t config = {
        .pattern_num = 2,
        .adc_pattern = pattern,
        .sample_freq_hz = SAMPLE_FREQ_HZ * 2, // two channels
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = ADC_DIGI_OUTPUT_FORMAT_TYPE1,
    };

    ret = adc_continuous_config(*handle, &config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "adc_continuous_config failed: %s", esp_err_to_name(ret));
        adc_continuous_deinit(*handle);
        return ret;
    }

    ret = adc_continuous_start(*handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "adc_continuous_start failed: %s", esp_err_to_name(ret));
        adc_continuous_deinit(*handle);
        return ret;
    }
    
    return ESP_OK;
}


static esp_err_t read_adc(adc_continuous_handle_t handle)
{
    int idxL = 0, idxR = 0;
    while ((idxL < SAMPLE_COUNT) || (idxR < SAMPLE_COUNT)) {
        uint32_t ret_num = 0;
        esp_err_t ret = adc_continuous_read(handle, buff, ADC_BUFF_SIZE, &ret_num, 100);
        if (ret == ESP_ERR_TIMEOUT) continue;
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "adc_continuous_read error: %s", esp_err_to_name(ret));
            break;
        }
        int items = ret_num / sizeof(adc_digi_output_data_t);
        adc_digi_output_data_t *items_ptr = (adc_digi_output_data_t *)buff;
        for (int i = 0; i < items; ++i) {
            uint32_t raw = items_ptr[i].type1.data;
            uint32_t chan = items_ptr[i].type1.channel;
            if (chan == ADC_CHANNEL_3) {
                if (idxL < SAMPLE_COUNT) samples_L[idxL++] = (uint16_t)raw;
            } else if (chan == ADC_CHANNEL_0) {
                if (idxR < SAMPLE_COUNT) samples_R[idxR++] = (uint16_t)raw;
            }
            if ((idxL >= SAMPLE_COUNT) && (idxR >= SAMPLE_COUNT)) break;
        }
    }
    return ESP_OK;
}


void app_main(void)
{
    esp_err_t err;
    adc_continuous_handle_t adc_handle = NULL;

    err = init_adc(&adc_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start ADC: %s", esp_err_to_name(err));
        return;
    }

    buff = heap_caps_malloc(ADC_BUFF_SIZE, MALLOC_CAP_DMA);
    if (!buff) {
        ESP_LOGE(TAG, "Failed to allocate buffer");
        adc_continuous_stop(adc_handle);
        adc_continuous_deinit(adc_handle);
        return;
    }

    float avg_angle = 0.0f;
    while (1) {
        err = read_adc(adc_handle);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to collect samples: %s", esp_err_to_name(err));
            break;
        }

        // for (int i = 0; i < SAMPLE_COUNT; ++i) {
        //     printf(">L:%u,R:%u\n", samples_L[i], samples_R[i]);
        // }
        // while (1) {
        //     vTaskDelay(pdMS_TO_TICKS(1000));
        // }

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

        int max_idx = 0;
        float max_corr = cross_corr[0];
        float avg_corr = 0;
        for (int i = 1; i < CORR_LEN; ++i) {
            if (cross_corr[i] > max_corr) {
                max_corr = cross_corr[i];
                max_idx = i;
            }
            avg_corr += cross_corr[i] / CORR_LEN;
        }
        int best_shift = max_idx - MAX_SHIFT;
        float corr_ratio = (avg_corr != 0.0f) ? (max_corr / avg_corr) : 0.0f;


        if(corr_ratio > 1.04f) {
            float time_diff_us = ((float)best_shift) * PERIOD_US;
            float angle = asinf((time_diff_us * 1e-6f * SOUND_SPEED_M_S) / MIC_DISTANCE_M) * (180.0f / M_PI);
            avg_angle = 0.9f * avg_angle + 0.1f * angle;
            printf("Estimated angle: %.2f degrees | Ratio: %.2f\n", avg_angle, corr_ratio);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }

    adc_continuous_stop(adc_handle);
    adc_continuous_deinit(adc_handle);
    heap_caps_free(buff);

    /* Keep the task alive */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}