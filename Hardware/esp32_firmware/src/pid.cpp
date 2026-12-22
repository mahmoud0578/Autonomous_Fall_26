#include "pid.h"
#include <Arduino.h>
#include <math.h>
#include "config_wheels.h"

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static constexpr int SAMPLE_TIME_MS = 30;

PIController::PIController(float kp, float ki, float kd, float outMin, float outMax)
    : kp_(kp), ki_(ki), kd_(kd), outMin_(outMin), outMax_(outMax), integral_(0.0f) {}

void PIController::reset() {
    integral_ = 0.0f;
}

float PIController::update(float error, float prev_error, float dt) {
    float candidate_integral = integral_ + error * dt;
    float derivative = (error - prev_error) / dt;
    float raw_output = (kp_ * error) + (ki_ * candidate_integral) + (kd_ * derivative);

    // Proper anti-windup: only integrate when output is not saturated in the same direction
    if ((raw_output <= outMax_ && raw_output >= outMin_) ||
        (raw_output > outMax_ && error < 0.0f) ||
        (raw_output < outMin_ && error > 0.0f)) {
        integral_ = candidate_integral;
    }

    float output = (kp_ * error) + (ki_ * integral_) + (kd_ * derivative);
    return constrain(output, outMin_, outMax_);
}

void IRAM_ATTR encoderISR_BL() {
    portENTER_CRITICAL_ISR(&mux);
    if (digitalRead(BL_ENC_B)) BL_Motor.encoderCount--;
    else                       BL_Motor.encoderCount++;
    portEXIT_CRITICAL_ISR(&mux);
}

void IRAM_ATTR encoderISR_FL() {
    portENTER_CRITICAL_ISR(&mux);
    if (digitalRead(FL_ENC_B)) FL_Motor.encoderCount--;
    else                       FL_Motor.encoderCount++;
    portEXIT_CRITICAL_ISR(&mux);
}

void IRAM_ATTR encoderISR_BR() {
    portENTER_CRITICAL_ISR(&mux);
    if (digitalRead(BR_ENC_B)) BR_Motor.encoderCount--;
    else                       BR_Motor.encoderCount++;
    portEXIT_CRITICAL_ISR(&mux);
}

void IRAM_ATTR encoderISR_FR() {
    portENTER_CRITICAL_ISR(&mux);
    if (digitalRead(FR_ENC_B)) FR_Motor.encoderCount--;
    else                       FR_Motor.encoderCount++;
    portEXIT_CRITICAL_ISR(&mux);
}

float countsToRPM(long deltaCount, float dt, int ppr) {
    return (deltaCount * 60.0f) / (ppr * dt);
}

void setMotor(int EN_pin, int IN1_pin, int IN2_pin, int pwm) {
    pwm = constrain(pwm, PWM_MIN, PWM_MAX);
    analogWrite(EN_pin, abs(pwm));

    if (pwm > 0) {
        digitalWrite(IN1_pin, LOW);
        digitalWrite(IN2_pin, HIGH);
    } else if (pwm < 0) {
        digitalWrite(IN1_pin, HIGH);
        digitalWrite(IN2_pin, LOW);
    } else {
        digitalWrite(IN1_pin, LOW);
        digitalWrite(IN2_pin, LOW);
    }
}

void apply_pid(void* passedConfig) {
    MotorConfig* motorConfig = (MotorConfig*)passedConfig;
    PIController pi = motorConfig->pi;
    QueueHandle_t targetQueue = motorConfig->M_queue;

    int32_t targetRPM_i = 0;   // Local to this wheel task (no cross-wheel race!)
    float targetRPM = 0.0f;
    long prevCount = 0;
    float prevError = 0.0f;
    unsigned long lastTime = millis();

    while (true) {
        if (xQueueReceive(targetQueue, &targetRPM_i, 0) == pdTRUE) {
            targetRPM = (float)targetRPM_i;
        }

        // Watchdog: zero target if Pi hasn't sent a command recently
        if ((millis() - last_cmd_ms) > CMD_WATCHDOG_MS) {
            targetRPM = 0.0f;
        }

        unsigned long now = millis();
        float dt = (now - lastTime) / 1000.0f;
        if (dt <= 0.001f) dt = SAMPLE_TIME_MS / 1000.0f;
        lastTime = now;

        long count;
        portENTER_CRITICAL(&mux);
        count = motorConfig->encoderCount;
        portEXIT_CRITICAL(&mux);

        long dCount = count - prevCount;
        prevCount = count;

        float measuredRPM = countsToRPM(dCount, dt, PPR);
        motorConfig->currentRPM = measuredRPM;

        int pwm = 0;
        if (fabsf(targetRPM) < 0.5f) {
            // Clean full stop when commanded to 0 RPM
            pi.reset();
            prevError = 0.0f;
            pwm = 0;
        } else {
            float error = targetRPM - measuredRPM;
            if (fabsf(error) < fabsf(targetRPM) * 0.05f) {
                error = 0.0f;
            }
            pwm = (int)lroundf(pi.update(error, prevError, dt));
            if (pwm != 0 && abs(pwm) < PWM_DEADZONE_MIN) {
                pwm = (pwm > 0) ? PWM_DEADZONE_MIN : -PWM_DEADZONE_MIN;
            }
            prevError = error;
        }

        setMotor(motorConfig->EN_pin, motorConfig->IN1_pin, motorConfig->IN2_pin, pwm);
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_TIME_MS));
    }
}
