#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "radio.h"
#include "inference.h"

/* Hardware pins on custom ESP32-S3 AirDrum PCB */
#define PIN_BTN_CAL     GPIO_NUM_0   /* SW2 (BOOT) -> calibrate zero pointing at redoblante */
#define PIN_LED_STATUS  GPIO_NUM_9   /* D1 via R11 (1k) */

#define A_SCALE 0.000488f
#define G_SCALE 0.070f
#define DEG2RAD 0.01745329252f
#define RAD2DEG 57.295779513f
#define CAL_SAMPLES 400              /* ~1.67 s of continuous stillness at 240 Hz */

typedef struct { ad_packet_t packet; uint8_t mac[6]; int rssi; } received_t;
static QueueHandle_t queue;
static uint8_t source[6];
static bool have_source = false, have_prev = false, calibrated = false, cal_active = true;
static uint32_t boot_id = 0, prev_seq = 0;
static uint64_t prev_t = 0;
static float prev_sample[10], window[WN][10];
static int filled = 0, since_peak = COOLDOWN;
static uint32_t predictions = 0, missing = 0, resets = 0;

/* Complementary filter & calibration state */
static float q_world[4] = {1.f, 0.f, 0.f, 0.f};
static float gyro_bias[3] = {0.f, 0.f, 0.f};
static float cal_acc_sum[3], cal_acc_sq[3], cal_gyr_sum[3];
static int cal_count = 0;
static TickType_t led_off_tick = 0;

static float norm3(const float v[3]) { return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]); }

static void q_unit(float q[4]) {
    float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    if (n > 1e-9f) { for (int i = 0; i < 4; i++) q[i] /= n; }
    else { q[0] = 1.f; q[1] = q[2] = q[3] = 0.f; }
}

static void q_mul(const float q[4], const float r[4], float out[4]) {
    out[0] = q[0]*r[0] - q[1]*r[1] - q[2]*r[2] - q[3]*r[3];
    out[1] = q[0]*r[1] + q[1]*r[0] + q[2]*r[3] - q[3]*r[2];
    out[2] = q[0]*r[2] - q[1]*r[3] + q[2]*r[0] + q[3]*r[1];
    out[3] = q[0]*r[3] + q[1]*r[2] - q[2]*r[1] + q[3]*r[0];
}

static void q_tilt_zero_yaw(const float a[3], float out[4]) {
    float n = norm3(a);
    if (n < 0.1f) { out[0] = 1.f; out[1] = out[2] = out[3] = 0.f; return; }
    float ux = a[0]/n, uy = a[1]/n, uz = a[2]/n;
    float w = 1.f + uz;
    if (w > 1e-6f) { out[0] = w; out[1] = uy; out[2] = -ux; out[3] = 0.f; q_unit(out); }
    else { out[0] = 0.f; out[1] = 1.f; out[2] = 0.f; out[3] = 0.f; }
    /* Remove any residual coupled yaw so stick heading = 0.0 deg (redoblante) */
    float yaw0 = atan2f(2.f*(out[0]*out[3] + out[1]*out[2]), 1.f - 2.f*(out[2]*out[2] + out[3]*out[3]));
    float qz[4] = { cosf(-0.5f * yaw0), 0.f, 0.f, sinf(-0.5f * yaw0) };
    float aligned[4];
    q_mul(qz, out, aligned);
    q_unit(aligned);
    memcpy(out, aligned, sizeof(aligned));
}

static void q_euler_deg(const float q[4], float *roll, float *pitch, float *yaw) {
    float w = q[0], x = q[1], y = q[2], z = q[3];
    float sp = 2.f * (w*y - z*x);
    if (sp > 1.f) sp = 1.f;
    if (sp < -1.f) sp = -1.f;
    *roll  = atan2f(2.f*(w*x + y*z), 1.f - 2.f*(x*x + y*y)) * RAD2DEG;
    *pitch = asinf(sp) * RAD2DEG;
    *yaw   = atan2f(2.f*(w*z + x*y), 1.f - 2.f*(y*y + z*z)) * RAD2DEG;
}

static void orientation_step(float q[4], const float a[3], const float g_dps[3], float dt) {
    float omega[3] = { g_dps[0]*DEG2RAD, g_dps[1]*DEG2RAD, g_dps[2]*DEG2RAD };
    float an = norm3(a), gn = norm3(g_dps);
    if (an > 0.85f && an < 1.15f && gn < 250.f) {
        /* Rotate world +Z (0,0,1) into body frame via conj(q) * (0,0,1) * q */
        float w = q[0], x = q[1], y = q[2], z = q[3];
        float gz_body[3] = { 2.f*(x*z - w*y), 2.f*(y*z + w*x), 1.f - 2.f*(x*x + y*y) };
        float ua[3] = { a[0]/an, a[1]/an, a[2]/an };
        float err[3] = {
            ua[1]*gz_body[2] - ua[2]*gz_body[1],
            ua[2]*gz_body[0] - ua[0]*gz_body[2],
            ua[0]*gz_body[1] - ua[1]*gz_body[0]
        };
        for (int i = 0; i < 3; i++) omega[i] += 1.8f * err[i];
    }
    float rate = norm3(omega);
    if (rate < 1e-7f) return;
    float half = 0.5f * rate * dt, s = sinf(half) / rate;
    float dq[4] = { cosf(half), omega[0]*s, omega[1]*s, omega[2]*s };
    float next[4];
    q_mul(q, dq, next);
    q_unit(next);
    memcpy(q, next, sizeof(next));
}

static void start_calibration(const char *reason) {
    cal_active = true;
    cal_count = 0;
    memset(cal_acc_sum, 0, sizeof(cal_acc_sum));
    memset(cal_acc_sq, 0, sizeof(cal_acc_sq));
    memset(cal_gyr_sum, 0, sizeof(cal_gyr_sum));
    gpio_set_level(PIN_LED_STATUS, 1); /* Solid ON while waiting for still zero */
    printf("# CALIBRATING ZERO (%s): apunta la baqueta quieta hacia REDOBLANTE (~1.7s)...\n", reason);
}

static void blink_calibrated_ok(void) {
    for (int i = 0; i < 3; i++) {
        gpio_set_level(PIN_LED_STATUS, 0); vTaskDelay(pdMS_TO_TICKS(70));
        gpio_set_level(PIN_LED_STATUS, 1); vTaskDelay(pdMS_TO_TICKS(70));
    }
    gpio_set_level(PIN_LED_STATUS, 0);
    led_off_tick = 0;
}

static void reset_window(void) {
    filled = 0;
    since_peak = COOLDOWN;
    have_prev = false;
    resets++;
}

static void receive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (!info || !data || len != sizeof(ad_packet_t)) return;
    received_t r;
    memcpy(&r.packet, data, sizeof(r.packet));
    if (r.packet.magic != AD_MAGIC || r.packet.version != AD_VERSION || r.packet.count != AD_BATCH) return;
    memcpy(r.mac, info->src_addr, 6);
    r.rssi = info->rx_ctrl ? info->rx_ctrl->rssi : 0;
    xQueueSend(queue, &r, 0);
}

static float energy(const float *x) {
    return G_SCALE * sqrtf(x[3]*x[3] + x[4]*x[4] + x[5]*x[5]);
}

static void push(const float x[10], uint64_t timestamp) {
    if (filled < WN) memcpy(window[filled++], x, 10 * sizeof(float));
    else {
        memmove(window, window + 1, (WN - 1) * 10 * sizeof(float));
        memcpy(window[WN - 1], x, 10 * sizeof(float));
    }
    if (since_peak < COOLDOWN) since_peak++;
    if (filled < WN || since_peak < COOLDOWN || cal_active) return;

    float e = energy(window[CENTER]);
    if (e < NN_THRESHOLD) return;
    for (int i = CENTER - RADIUS; i <= CENTER + RADIUS; i++) {
        if (energy(window[i]) > e) return;
    }
    since_peak = 0;
    float confidence = 0.f;
    int cls = ad_predict(window, &confidence);
    predictions++;

    float roll, pitch, yaw;
    q_euler_deg(&window[CENTER][6], &roll, &pitch, &yaw);
    const char *label = (confidence >= NN_CONFIDENCE) ? nn_labels[cls] : "incierto";
    printf("PRED,%s,%.3f,peak_dps=%.1f,yaw=%+.1f,pitch=%+.1f,roll=%+.1f,t_us=%"PRIu64"\n",
           label, confidence, e, yaw, pitch, roll, timestamp);

    if (cls > 0 && confidence >= NN_CONFIDENCE) {
        gpio_set_level(PIN_LED_STATUS, 1);
        led_off_tick = xTaskGetTickCount() + pdMS_TO_TICKS(50);
    }
}

static void step_calibration(const float a[3], const float g_raw[3]) {
    float an = norm3(a), gn = norm3(g_raw);
    if (gn > 15.f || an < 0.85f || an > 1.15f) {
        cal_count = 0;
        memset(cal_acc_sum, 0, sizeof(cal_acc_sum));
        memset(cal_acc_sq, 0, sizeof(cal_acc_sq));
        memset(cal_gyr_sum, 0, sizeof(cal_gyr_sum));
        return;
    }
    for (int i = 0; i < 3; i++) {
        cal_acc_sum[i] += a[i];
        cal_acc_sq[i]  += a[i] * a[i];
        cal_gyr_sum[i] += g_raw[i];
    }
    if (++cal_count >= CAL_SAMPLES) {
        float av[3], gv[3], max_std = 0.f;
        for (int i = 0; i < 3; i++) {
            av[i] = cal_acc_sum[i] / CAL_SAMPLES;
            gv[i] = cal_gyr_sum[i] / CAL_SAMPLES;
            float var = fmaxf(0.f, cal_acc_sq[i] / CAL_SAMPLES - av[i] * av[i]);
            float sd = sqrtf(var);
            if (sd > max_std) max_std = sd;
        }
        if (max_std > 0.025f) {
            cal_count = 0;
            memset(cal_acc_sum, 0, sizeof(cal_acc_sum));
            memset(cal_acc_sq, 0, sizeof(cal_acc_sq));
            memset(cal_gyr_sum, 0, sizeof(cal_gyr_sum));
            return;
        }
        memcpy(gyro_bias, gv, sizeof(gyro_bias));
        q_tilt_zero_yaw(av, q_world);
        cal_active = false;
        calibrated = true;
        reset_window();
        float r, p, y;
        q_euler_deg(q_world, &r, &p, &y);
        printf("# ZERO CALIBRATED! yaw=%.1f pitch=%.1f roll=%.1f | bias=(%+.2f,%+.2f,%+.2f) dps\n",
               y, p, r, gyro_bias[0], gyro_bias[1], gyro_bias[2]);
        blink_calibrated_ok();
    }
}

static void ingest(ad_sample_t s) {
    float raw[6] = { s.ax, s.ay, s.az, s.gx, s.gy, s.gz };
    for (int i = 0; i < 6; i++) {
        if (fabsf(raw[i]) >= 32760.f) { reset_window(); return; }
    }
    float a[3] = { raw[0]*A_SCALE, raw[1]*A_SCALE, raw[2]*A_SCALE };
    float g_raw[3] = { raw[3]*G_SCALE, raw[4]*G_SCALE, raw[5]*G_SCALE };

    if (cal_active) {
        step_calibration(a, g_raw);
        prev_seq = s.seq;
        prev_t = s.t_us;
        have_prev = false;
        return;
    }

    float g_corr[3] = { g_raw[0] - gyro_bias[0], g_raw[1] - gyro_bias[1], g_raw[2] - gyro_bias[2] };
    if (!have_prev) {
        if (!calibrated) q_tilt_zero_yaw(a, q_world);
    } else {
        uint32_t step = s.seq - prev_seq;
        if (!step || step > 0x7fffffffu || s.t_us <= prev_t) return;
        uint64_t dt_us = s.t_us - prev_t;
        missing += step - 1;
        float dt = (float)dt_us * 1e-6f;
        if (dt <= 0.05f) orientation_step(q_world, a, g_corr, dt);
        if (step > 5 || dt_us < 2000ull * step || dt_us > 6500ull * step) {
            reset_window();
        } else {
            for (uint32_t j = 1; j < step; j++) {
                float frac = (float)j / step, y[10];
                for (int k = 0; k < 10; k++) y[k] = prev_sample[k] + (k < 6 ? (raw[k] - prev_sample[k]) : (q_world[k - 6] - prev_sample[k])) * frac;
                q_unit(&y[6]);
                push(y, prev_t + dt_us * j / step);
            }
        }
    }

    float cur[10];
    memcpy(cur, raw, 6 * sizeof(float));
    memcpy(&cur[6], q_world, 4 * sizeof(float));
    push(cur, s.t_us);
    memcpy(prev_sample, cur, sizeof(cur));
    prev_seq = s.seq;
    prev_t = s.t_us;
    have_prev = true;
}

static void gpio_setup(void) {
    gpio_config_t led_cfg = {
        .pin_bit_mask = 1ULL << PIN_LED_STATUS,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&led_cfg);
    gpio_set_level(PIN_LED_STATUS, 1); /* ON until first calibration completes */

    gpio_config_t btn_cfg = {
        .pin_bit_mask = 1ULL << PIN_BTN_CAL,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&btn_cfg);
}

void app_main(void) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    gpio_setup();
    queue = xQueueCreate(96, sizeof(received_t));
    configASSERT(queue);
    ad_radio_init();
    ESP_ERROR_CHECK(esp_now_register_recv_cb(receive));

    printf("# AIRDRUM SPATIAL NN READY ch=%d classes=%d in=%d threshold=%.1f dps confidence=%.2f\n",
           AD_CHANNEL, NN_OUT, NN_IN, NN_THRESHOLD, NN_CONFIDENCE);
    printf("# [CAL] LED D1 encendido = esperando cero. Apunta quieta al REDOBLANTE (~1.7s) o presiona SW2 (BOOT) para recalibrar.\n");

    received_t r;
    uint32_t packets = 0;
    bool btn_last = true;
    TickType_t btn_debounce = 0;

    for (;;) {
        TickType_t now = xTaskGetTickCount();
        if (!cal_active && led_off_tick && (int32_t)(now - led_off_tick) >= 0) {
            gpio_set_level(PIN_LED_STATUS, 0);
            led_off_tick = 0;
        }
        bool btn_now = (gpio_get_level(PIN_BTN_CAL) != 0);
        if (!btn_now && btn_last && (int32_t)(now - btn_debounce) >= 0) {
            btn_debounce = now + pdMS_TO_TICKS(300);
            start_calibration("boton SW2/BOOT");
        }
        btn_last = btn_now;

        if (xQueueReceive(queue, &r, pdMS_TO_TICKS(20)) == pdTRUE) {
            if (!have_source) {
                memcpy(source, r.mac, 6);
                have_source = true;
                boot_id = r.packet.boot_id;
                printf("# STICK CONNECTED %02x:%02x:%02x:%02x:%02x:%02x\n",
                       source[0], source[1], source[2], source[3], source[4], source[5]);
                start_calibration("conexion inicial");
            }
            if (memcmp(source, r.mac, 6) != 0) continue;
            if (boot_id != r.packet.boot_id) {
                boot_id = r.packet.boot_id;
                reset_window();
                start_calibration("reinicio de baqueta");
            }
            for (int i = 0; i < r.packet.count; i++) ingest(r.packet.samples[i]);
            if (++packets % 300 == 0) {
                float rl, pt, yw;
                q_euler_deg(q_world, &rl, &pt, &yw);
                printf("# packets=%"PRIu32" predictions=%"PRIu32" missing=%"PRIu32" resets=%"PRIu32" rssi=%d yaw=%+.1f cal=%d\n",
                       packets, predictions, missing, resets, r.rssi, yw, calibrated ? 1 : 0);
            }
        }
    }
}
