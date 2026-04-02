// src/main.c
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/i2s_std.h"
#include "esp_check.h"

static const char *TAG = "i2s_doa";

// ====== User configuration ======
#define I2S_SAMPLE_RATE (48000)
#define I2S_BITS_PER_SAMPLE (32) // INMP441 outputs 24-bit MSB aligned in 32-bit slots
#define I2S_SLOT_MODE I2S_SLOT_MODE_STEREO
#define I2S_DMA_DESC (8)
#define I2S_DMA_FRAME_NUM (256)

#define GPIO_I2S_BCLK (7)
#define GPIO_I2S_WS (15)
#define GPIO_I2S_SD (16)

#define FRAME_LEN (1024) // Stereo frames per processing block
#define MIC_BASELINE_M (0.075f) // 7.5 cm mic spacing; adjust to your build
#define SPEED_OF_SOUND (343.0f) // m/s at ~20°C
#define MAX_ABS_ANGLE_DEG (90.0f)

#define ENABLE_ANGLE_SMOOTHING 1
#define ANGLE_ALPHA (0.85f) // 0..1; higher = more smoothing

// If channels are reversed (e.g., wiring or LR strap mismatch), set this to 1 to swap in software.
#define SWAP_CHANNELS 0

// ====== Derived parameters ======
static inline int calc_max_lag_samples(void) {
    // Maximum possible sample delay from geometry: ceil(d * fs / c)
    float max_delay = MIC_BASELINE_M * ((float)I2S_SAMPLE_RATE) / SPEED_OF_SOUND;
    int ml = (int) ceilf(max_delay);
    // Add a safety margin of one sample
    return ml + 1;
}

// ====== Simple DC removal (1st-order high-pass) ======
typedef struct {
    float x1;
    float y1;
    float a;
} hp_state_t;

static void hp_init(hp_state_t *st, float fc) {
    float a = expf(-2.0f * (float)M_PI * fc / (float)I2S_SAMPLE_RATE);
    st->x1 = 0.0f;
    st->y1 = 0.0f;
    st->a = a;
}

static inline float hp_process(hp_state_t *st, float x) {
    float y = st->a * (st->y1 + x - st->x1);
    st->x1 = x;
    st->y1 = y;
    return y;
}

// ====== NCC-based TDOA estimation over limited lags ======
static float ncc_tdoa(const float *x, const float *y, int N, int maxLag, int *bestLag, float *peakCorr) {
    float bestR = -2.0f;
    int bestL = 0;
    for (int lag = -maxLag; lag <= maxLag; ++lag) {
        int startX = 0;
        int startY = 0;
        int count = N;
        if (lag > 0) {
            startY = lag;
            count = N - lag;
        } else if (lag < 0) {
            startX = -lag;
            count = N + lag;
        }
        if (count <= 16) continue; // ignore tiny overlaps

        double num = 0.0;
        double ex = 0.0, ey = 0.0;
        int end = startX + count;
        int ix = startX;
        int iy = startY;
        
        for (; ix < end; ++ix, ++iy) {
            float xx = x[ix];
            float yy = y[iy];
            num += (double)xx * (double)yy;
            ex += (double)xx * (double)xx;
            ey += (double)yy * (double)yy;
        }
        
        double denom = sqrt(ex * ey) + 1e-12;
        float r = (float)(num / denom);
        if (r > bestR) {
            bestR = r;
            bestL = lag;
        }
    }
    *bestLag = bestL;
    *peakCorr = bestR;
    // Return TDOA in seconds
    return ((float)bestL) / (float)I2S_SAMPLE_RATE;
}

// ====== Angle computation ======
static float tdoa_to_angle_deg(float tdoa_s) {
    float s = (SPEED_OF_SOUND * tdoa_s) / MIC_BASELINE_M; 
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    
    float theta = asinf(s) * (180.0f / (float)M_PI);
    
    // Clamp to [-90, 90] just in case
    if (theta > MAX_ABS_ANGLE_DEG) theta = MAX_ABS_ANGLE_DEG;
    if (theta < -MAX_ABS_ANGLE_DEG) theta = -MAX_ABS_ANGLE_DEG;
    
    return theta;
}

static void print_banner(void) {
    printf("\n=== ESP32-S3 I2S 2-Mic DOA ===\n");
    printf("Sample rate: %d Hz, Frame: %d, Mic spacing: %.3f m\n", I2S_SAMPLE_RATE, FRAME_LEN, MIC_BASELINE_M);
    printf("Max lag (samples): %d\n\n", calc_max_lag_samples());
}

void app_main(void) {
    esp_err_t err;
    print_banner();

    // 1) Create I2S RX channel
    i2s_chan_handle_t rx_chan;
    i2s_chan_config_t chan_cfg = {
        .id = I2S_NUM_0,
        .role = I2S_ROLE_MASTER,
        .dma_desc_num = I2S_DMA_DESC,
        .dma_frame_num = I2S_DMA_FRAME_NUM,
        .auto_clear = true,
        .intr_priority = 0
    };
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, NULL, &rx_chan));

    // 2) Configure standard Philips I2S mode, stereo, 32-bit slots
    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(I2S_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_BITS_PER_SAMPLE, I2S_SLOT_MODE),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = GPIO_I2S_BCLK,
            .ws = GPIO_I2S_WS,
            .dout = I2S_GPIO_UNUSED,
            .din = GPIO_I2S_SD,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false
            }
        }
    };
    
    // Ensure both slots captured
    std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT | I2S_STD_SLOT_RIGHT;
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx_chan, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(rx_chan));
    ESP_LOGI(TAG, "I2S RX channel enabled");

    // 3) Allocate buffers
    const size_t bytes_per_frame = (I2S_BITS_PER_SAMPLE / 8) * 2; // stereo
    const size_t buf_bytes = FRAME_LEN * bytes_per_frame;
    uint8_t *i2s_raw = (uint8_t *)heap_caps_malloc(buf_bytes, MALLOC_CAP_DEFAULT);
    float *left = (float *)heap_caps_malloc(FRAME_LEN * sizeof(float), MALLOC_CAP_DEFAULT);
    float *right = (float *)heap_caps_malloc(FRAME_LEN * sizeof(float), MALLOC_CAP_DEFAULT);

    if (!i2s_raw || !left || !right) {
        ESP_LOGE(TAG, "Buffer allocation failed");
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_restart();
        return;
    }

    // 4) Initialize pre-processing
    hp_state_t hpL, hpR;
    hp_init(&hpL, 20.0f); // 20 Hz, gentle DC removal
    hp_init(&hpR, 20.0f);
    
    const int maxLag = calc_max_lag_samples();
    float angle_deg_smoothed = 0.0f;
    bool first_angle = true;

    // 5) Main loop
    while (1) {
        size_t got = 0;
        err = i2s_channel_read(rx_chan, i2s_raw, buf_bytes, &got, portMAX_DELAY);
        if (err != ESP_OK || got != buf_bytes) {
            ESP_LOGW(TAG, "i2s read: err = %d, got=%u/%u bytes", err, (unsigned)got, (unsigned)buf_bytes);
            continue;
        }

        // Deinterleave: data is interleaved 32-bit L, 32-bit R in Philips I2S
        const int32_t *p = (const int32_t *)i2s_raw;
        for (int n = 0; n < FRAME_LEN; ++n) {
            int32_t sampleL = p[2 * n + 0];
            int32_t sampleR = p[2 * n + 1];

#if SWAP_CHANNELS
            int32_t tmp = sampleL;
            sampleL = sampleR;
            sampleR = tmp;
#endif

            // INMP441 is 24-bit in 32-bit container; right-shift to normalize
            sampleL >>= 8;
            sampleR >>= 8;
            
            // Scale to [-1, 1] with 24-bit full-scale = 8388608
            float fl = (float)sampleL / 8388608.0f;
            float fr = (float)sampleR / 8388608.0f;
            
            // Simple DC removal
            left[n] = hp_process(&hpL, fl);
            right[n] = hp_process(&hpR, fr);
        }

        // Compute TDOA via NCC across small lag window
        int bestLag = 0;
        float peakR = 0.0f;
        float tdoa_s = ncc_tdoa(left, right, FRAME_LEN, maxLag, &bestLag, &peakR);
        float angle_deg = tdoa_to_angle_deg(tdoa_s);

#if ENABLE_ANGLE_SMOOTHING
        if (first_angle) {
            angle_deg_smoothed = angle_deg;
            first_angle = false;
        } else {
            angle_deg_smoothed = ANGLE_ALPHA * angle_deg_smoothed + (1.0f - ANGLE_ALPHA) * angle_deg;
        }
        float out_angle = angle_deg_smoothed;
#else
        float out_angle = angle_deg;
#endif

        // Diagnostics: RMS levels and correlation peak
        double rmsL = 0.0, rmsR = 0.0;
        for (int i = 0; i < FRAME_LEN; ++i) {
            rmsL += (double)left[i] * (double)left[i];
            rmsR += (double)right[i] * (double)right[i];
        }
        rmsL = sqrt(rmsL / FRAME_LEN);
        rmsR = sqrt(rmsR / FRAME_LEN);

        // Print one line per frame
        printf("lag=%+3d samp tdoa = %.5f ms angle = %.1f deg peak = %.3f rmsL = %.3f rmsR=%.3f\n",
               bestLag, 1e3f * tdoa_s, out_angle, peakR, (float)rmsL, (float)rmsR);
    }
}