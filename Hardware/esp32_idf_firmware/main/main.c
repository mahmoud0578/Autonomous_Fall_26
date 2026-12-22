/*
 * MCT443s Autonomous Mobile Robot — ESP32-S3 Production Motor & Encoder Firmware (ESP-IDF v6.1)
 *
 * Uses exact established hardware pinout & calibrated PI gains from Notsuperman7/Mobile_robot:
 *   BL (Back Left):   EN=6,  IN1=7,  IN2=15, ENC_A=5,  ENC_B=4
 *   BR (Back Right):  EN=18, IN1=8,  IN2=9,  ENC_A=16, ENC_B=17
 *   FL (Front Left):  EN=41, IN1=40, IN2=39, ENC_A=2,  ENC_B=1
 *   FR (Front Right): EN=47, IN1=21, IN2=20, ENC_A=19, ENC_B=48
 *   PPR = 515 | PWM range = -240..240 | Watchdog = 600 ms
 *
 * USB-Serial Protocol on UART0 (115200 8N1 -> COM6 on Windows / /dev/ttyACM0 on Pi 5):
 *   RX from Pi:
 *     "W <fl> <fr> <bl> <br>\n"   -> Closed-loop target RPMs [FL, FR, BL, BR]
 *     "P <fl> <fr> <bl> <br>\n"   -> Open-loop raw PWM override (-240..240) for testing
 *     "S\n"                       -> Immediate stop all motors
 *     "PING\n"                    -> Replies "PONG\n"
 *   TX to Pi (20 Hz):
 *     "E <fl_rpm> <fr_rpm> <bl_rpm> <br_rpm> <fl_cnt> <fr_cnt> <bl_cnt> <br_cnt>\n"
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// --- Established Hardware Pin Map ---
#define BL_IN1    7
#define BL_IN2    15
#define BL_EN     6
#define BL_ENC_A  5
#define BL_ENC_B  4

#define FL_IN1    40
#define FL_IN2    39
#define FL_EN     41
#define FL_ENC_A  2
#define FL_ENC_B  1

#define BR_IN1    8
#define BR_IN2    9
#define BR_EN     18
#define BR_ENC_A  16
#define BR_ENC_B  17

#define FR_IN1    21
#define FR_IN2    20
#define FR_EN     47
#define FR_ENC_A  19
#define FR_ENC_B  48

// --- Constants & Calibrated PI Gains ---
#define PPR                515
#define PWM_MIN           -240
#define PWM_MAX            240
#define PWM_DEADZONE_MIN   40
#define PID_PERIOD_MS      30
#define TELEMETRY_MS       50     // 20 Hz
#define CMD_WATCHDOG_US    600000 // 600 ms safety stop

#define UART_PORT          UART_NUM_0
#define UART_BAUD          115200

typedef enum {
    MODE_RPM = 0,
    MODE_RAW_PWM = 1,
} ControlMode;

typedef struct {
    const char *name;
    int en_pin;
    int in1_pin;
    int in2_pin;
    int enc_a_pin;
    int enc_b_pin;
    ledc_channel_t pwm_channel;
    float kp;
    float ki;
    float kd;

    volatile int32_t enc_count;
    volatile float current_rpm;
    volatile float target_rpm;
    volatile int target_pwm;

    float integral;
    float prev_error;
    int32_t prev_count;
} Wheel;

// Array order matches ROS 2 [FL, FR, BL, BR]
static Wheel wheels[4] = {
    { "FL", FL_EN, FL_IN1, FL_IN2, FL_ENC_A, FL_ENC_B, LEDC_CHANNEL_0, 4.0198f * 1.4f, 0.0268f * 15.0f, 0.0f, 0, 0.0f, 0.0f, 0, 0.0f, 0.0f, 0 },
    { "FR", FR_EN, FR_IN1, FR_IN2, FR_ENC_A, FR_ENC_B, LEDC_CHANNEL_1, 4.0046f * 1.4f, 0.0267f * 15.0f, 0.0f, 0, 0.0f, 0.0f, 0, 0.0f, 0.0f, 0 },
    { "BL", BL_EN, BL_IN1, BL_IN2, BL_ENC_A, BL_ENC_B, LEDC_CHANNEL_2, 3.9619f * 1.4f, 0.0297f * 15.0f, 0.0f, 0, 0.0f, 0.0f, 0, 0.0f, 0.0f, 0 },
    { "BR", BR_EN, BR_IN1, BR_IN2, BR_ENC_A, BR_ENC_B, LEDC_CHANNEL_3, 4.2489f * 1.4f, 0.0283f * 15.0f, 0.0f, 0, 0.0f, 0.0f, 0, 0.0f, 0.0f, 0 },
};

static portMUX_TYPE enc_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile ControlMode ctrl_mode = MODE_RPM;
static volatile int64_t last_cmd_us = 0;

static void IRAM_ATTR encoder_isr_handler(void *arg) {
    Wheel *w = (Wheel *)arg;
    int b = gpio_get_level((gpio_num_t)w->enc_b_pin);
    portENTER_CRITICAL_ISR(&enc_mux);
    if (b) {
        w->enc_count--;
    } else {
        w->enc_count++;
    }
    portEXIT_CRITICAL_ISR(&enc_mux);
}

static inline int clamp_int(int v, int lo, int hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void set_motor_pwm(const Wheel *w, int pwm) {
    pwm = clamp_int(pwm, PWM_MIN, PWM_MAX);
    uint32_t duty = (uint32_t)(pwm < 0 ? -pwm : pwm);

    // Exact polarity matching Notsuperman7/Mobile_robot/src/pid.cpp
    if (pwm > 0) {
        gpio_set_level((gpio_num_t)w->in1_pin, 0);
        gpio_set_level((gpio_num_t)w->in2_pin, 1);
    } else if (pwm < 0) {
        gpio_set_level((gpio_num_t)w->in1_pin, 1);
        gpio_set_level((gpio_num_t)w->in2_pin, 0);
    } else {
        gpio_set_level((gpio_num_t)w->in1_pin, 0);
        gpio_set_level((gpio_num_t)w->in2_pin, 0);
    }

    ledc_set_duty(LEDC_LOW_SPEED_MODE, w->pwm_channel, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, w->pwm_channel);
}

static void stop_all_motors(void) {
    for (int i = 0; i < 4; i++) {
        wheels[i].target_rpm = 0.0f;
        wheels[i].target_pwm = 0;
        wheels[i].integral = 0.0f;
        wheels[i].prev_error = 0.0f;
        set_motor_pwm(&wheels[i], 0);
    }
}

static void init_hardware(void) {
    // 1. LEDC PWM timer (8-bit 0..255 @ 10 kHz)
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 10000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    // 2. GPIO ISR service
    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    for (int i = 0; i < 4; i++) {
        Wheel *w = &wheels[i];

        // Direction pins
        gpio_config_t dir_cfg = {
            .pin_bit_mask = (1ULL << w->in1_pin) | (1ULL << w->in2_pin),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&dir_cfg));
        gpio_set_level((gpio_num_t)w->in1_pin, 0);
        gpio_set_level((gpio_num_t)w->in2_pin, 0);

        // PWM EN channel
        ledc_channel_config_t ch_cfg = {
            .gpio_num = w->en_pin,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = w->pwm_channel,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));

        // Encoder A (rising interrupt + pull-up)
        gpio_config_t enc_a_cfg = {
            .pin_bit_mask = (1ULL << w->enc_a_pin),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_POSEDGE,
        };
        ESP_ERROR_CHECK(gpio_config(&enc_a_cfg));

        // Encoder B (input + pull-up)
        gpio_config_t enc_b_cfg = {
            .pin_bit_mask = (1ULL << w->enc_b_pin),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&enc_b_cfg));

        ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t)w->enc_a_pin, encoder_isr_handler, (void *)w));
    }

    // 3. UART0 serial bridge @ 115200 baud
    uart_config_t uart_cfg = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &uart_cfg));
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, 2048, 2048, 0, NULL, 0));
}

static void control_task(void *arg) {
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    int64_t prev_us = esp_timer_get_time();

    while (true) {
        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - prev_us) / 1000000.0f;
        if (dt < 0.005f || dt > 0.25f) {
            dt = PID_PERIOD_MS / 1000.0f;
        }
        prev_us = now_us;

        bool timed_out = (now_us - last_cmd_us) > CMD_WATCHDOG_US;

        for (int i = 0; i < 4; i++) {
            Wheel *w = &wheels[i];

            int32_t count;
            portENTER_CRITICAL(&enc_mux);
            count = w->enc_count;
            portEXIT_CRITICAL(&enc_mux);

            int32_t delta = count - w->prev_count;
            w->prev_count = count;
            float measured_rpm = ((float)delta * 60.0f) / ((float)PPR * dt);
            w->current_rpm = measured_rpm;

            if (timed_out) {
                w->integral = 0.0f;
                w->prev_error = 0.0f;
                set_motor_pwm(w, 0);
                continue;
            }

            if (ctrl_mode == MODE_RAW_PWM) {
                w->integral = 0.0f;
                w->prev_error = 0.0f;
                set_motor_pwm(w, w->target_pwm);
                continue;
            }

            float target = w->target_rpm;
            if (fabsf(target) < 0.5f) {
                w->integral = 0.0f;
                w->prev_error = 0.0f;
                set_motor_pwm(w, 0);
                continue;
            }

            float error = target - measured_rpm;
            if (fabsf(error) < fabsf(target) * 0.05f) {
                error = 0.0f;
            }

            float cand_i = w->integral + error * dt;
            float deriv = (error - w->prev_error) / dt;
            float raw_out = (w->kp * error) + (w->ki * cand_i) + (w->kd * deriv);

            // Anti-windup
            if ((raw_out <= PWM_MAX && raw_out >= PWM_MIN) ||
                (raw_out > PWM_MAX && error < 0.0f) ||
                (raw_out < PWM_MIN && error > 0.0f)) {
                w->integral = cand_i;
            }

            float out_f = (w->kp * error) + (w->ki * w->integral) + (w->kd * deriv);
            int pwm = clamp_int((int)lroundf(out_f), PWM_MIN, PWM_MAX);
            if (pwm != 0 && abs(pwm) < PWM_DEADZONE_MIN) {
                pwm = (pwm > 0) ? PWM_DEADZONE_MIN : -PWM_DEADZONE_MIN;
            }

            w->prev_error = error;
            set_motor_pwm(w, pwm);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PID_PERIOD_MS));
    }
}

static void telemetry_task(void *arg) {
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    char tx_buf[128];

    while (true) {
        int32_t c0, c1, c2, c3;
        portENTER_CRITICAL(&enc_mux);
        c0 = wheels[0].enc_count;
        c1 = wheels[1].enc_count;
        c2 = wheels[2].enc_count;
        c3 = wheels[3].enc_count;
        portEXIT_CRITICAL(&enc_mux);

        int n = snprintf(
            tx_buf, sizeof(tx_buf),
            "E %d %d %d %d %ld %ld %ld %ld\n",
            (int)lroundf(wheels[0].current_rpm),
            (int)lroundf(wheels[1].current_rpm),
            (int)lroundf(wheels[2].current_rpm),
            (int)lroundf(wheels[3].current_rpm),
            (long)c0, (long)c1, (long)c2, (long)c3
        );
        if (n > 0) {
            uart_write_bytes(UART_PORT, tx_buf, (size_t)n);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TELEMETRY_MS));
    }
}

static void handle_line(const char *line) {
    if (strncmp(line, "PING", 4) == 0) {
        const char *pong = "PONG\n";
        uart_write_bytes(UART_PORT, pong, strlen(pong));
        return;
    }
    if (line[0] == 'S' || line[0] == 's') {
        last_cmd_us = 0;
        stop_all_motors();
        return;
    }
    int v0 = 0, v1 = 0, v2 = 0, v3 = 0;
    if (line[0] == 'W' && sscanf(line + 1, "%d %d %d %d", &v0, &v1, &v2, &v3) == 4) {
        ctrl_mode = MODE_RPM;
        wheels[0].target_rpm = (float)v0;
        wheels[1].target_rpm = (float)v1;
        wheels[2].target_rpm = (float)v2;
        wheels[3].target_rpm = (float)v3;
        last_cmd_us = esp_timer_get_time();
        return;
    }
    if (line[0] == 'P' && sscanf(line + 1, "%d %d %d %d", &v0, &v1, &v2, &v3) == 4) {
        ctrl_mode = MODE_RAW_PWM;
        wheels[0].target_pwm = clamp_int(v0, PWM_MIN, PWM_MAX);
        wheels[1].target_pwm = clamp_int(v1, PWM_MIN, PWM_MAX);
        wheels[2].target_pwm = clamp_int(v2, PWM_MIN, PWM_MAX);
        wheels[3].target_pwm = clamp_int(v3, PWM_MIN, PWM_MAX);
        last_cmd_us = esp_timer_get_time();
        return;
    }
}

static void uart_rx_task(void *arg) {
    (void)arg;
    uint8_t rx_chunk[128];
    char line_buf[128];
    size_t line_len = 0;

    while (true) {
        int len = uart_read_bytes(UART_PORT, rx_chunk, sizeof(rx_chunk), pdMS_TO_TICKS(20));
        for (int i = 0; i < len; i++) {
            char c = (char)rx_chunk[i];
            if (c == '\r') continue;
            if (c == '\n') {
                if (line_len > 0) {
                    line_buf[line_len] = '\0';
                    handle_line(line_buf);
                    line_len = 0;
                }
            } else if (line_len + 1 < sizeof(line_buf)) {
                line_buf[line_len++] = c;
            } else {
                line_len = 0;
            }
        }
    }
}

void app_main(void) {
    init_hardware();
    stop_all_motors();

    const char *ready = "READY MCT443S_ESP32S3_V1\n";
    uart_write_bytes(UART_PORT, ready, strlen(ready));

    xTaskCreatePinnedToCore(control_task,   "ctrl_task", 4096, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(uart_rx_task,   "rx_task",   4096, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(telemetry_task, "tx_task",   4096, NULL, 3, NULL, 0);
}
