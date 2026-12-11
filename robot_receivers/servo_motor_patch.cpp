// File: robot_receivers/servo_motor_patch.cpp
//
// DC motor addition for the servo receiver (ESP32_Servotest/main/espnow_servo.cpp, ESP-IDF 5.x).
// Not a stand-alone program: copy the pieces below into your receiver.
//
// The watch (Servo app -> MOTOR) sends the same 8-byte servo_packet_t as for the servo, with
//     type  = 4 (SERVO_PKT_MOTOR)
//     angle = speed 0..100 (%)
//     flags = 0x01 forward, 0x02 reverse, 0 = stop
// every 100 ms while the MOTOR screen is open, and a few STOP packets when it is left.
//
// Wiring: any H-bridge driven by two PWM-able inputs (DRV8833, TB6612 with PWMA tied high / STBY high, L9110S,
// L298N with ENA jumpered on). IN1 = forward pin, IN2 = reverse pin. Pins below are examples (not 19, 20, 22..32
// on the ESP32-S3, and not the servo pin); change them to your wiring.
#include "driver/ledc.h"
#include "esp_timer.h"

#define MOTOR_IN1_GPIO      11
#define MOTOR_IN2_GPIO      12
#define MOTOR_PWM_HZ        20000                 // above hearing range
#define MOTOR_PWM_BITS      LEDC_TIMER_10_BIT
#define MOTOR_TIMEOUT_US    600000                // no MOTOR packet for this long -> stop
#define MOTOR_DEAD_TIME_MS  120                   // pause when the direction flips, protects the driver and gearbox
#define MOTOR_MIN_DUTY_PCT  0                     // raise (e.g. 20) if your motor does not start at low speeds

static uint8_t  s_m_dir = 0, s_m_speed = 0;       // what is applied now
static int64_t  s_m_last_pkt_us = 0;
static int64_t  s_m_dir_changed_us = 0;

static void motor_pwm(ledc_channel_t ch, int pct) {
    uint32_t max = (1u << MOTOR_PWM_BITS) - 1;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, (max * (uint32_t)pct) / 100);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

// Call once from app_main / your init.
static void motor_init(void) {
    ledc_timer_config_t t = {};
    t.speed_mode = LEDC_LOW_SPEED_MODE;
    t.duty_resolution = MOTOR_PWM_BITS;
    t.timer_num = LEDC_TIMER_1;                   // pick a timer the servo code does not use
    t.freq_hz = MOTOR_PWM_HZ;
    t.clk_cfg = LEDC_AUTO_CLK;
    ledc_timer_config(&t);
    const int pins[2] = { MOTOR_IN1_GPIO, MOTOR_IN2_GPIO };
    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t c = {};
        c.gpio_num = pins[i];
        c.speed_mode = LEDC_LOW_SPEED_MODE;
        c.channel = (ledc_channel_t)(LEDC_CHANNEL_6 + i);   // pick channels the servo code does not use
        c.timer_sel = LEDC_TIMER_1;
        c.duty = 0;
        ledc_channel_config(&c);
    }
}

// dir: 0 stop, 1 forward, 2 reverse; speed 0..100
static void motor_apply(uint8_t dir, uint8_t speed) {
    int pct = speed > 100 ? 100 : speed;
    if (pct > 0 && pct < MOTOR_MIN_DUTY_PCT) pct = MOTOR_MIN_DUTY_PCT;
    if (dir == 0 || speed == 0) { motor_pwm(LEDC_CHANNEL_6, 0); motor_pwm(LEDC_CHANNEL_7, 0); s_m_dir = 0; s_m_speed = 0; return; }
    if (dir != s_m_dir && s_m_dir != 0) {                       // reversing: coast to a stop first
        motor_pwm(LEDC_CHANNEL_6, 0); motor_pwm(LEDC_CHANNEL_7, 0);
        vTaskDelay(pdMS_TO_TICKS(MOTOR_DEAD_TIME_MS));
    }
    motor_pwm(LEDC_CHANNEL_6, dir == 1 ? pct : 0);              // IN1 = forward
    motor_pwm(LEDC_CHANNEL_7, dir == 2 ? pct : 0);              // IN2 = reverse
    s_m_dir = dir; s_m_speed = (uint8_t)pct;
}

// 1) In the ESP-NOW receive handling (where DISCOVER / CMD are switched on pkt->type) add:
//
//        case 4: {   // SERVO_PKT_MOTOR
//            uint8_t d = (pkt->flags & 0x01) ? 1 : ((pkt->flags & 0x02) ? 2 : 0);
//            motor_apply(d, pkt->angle);
//            s_m_last_pkt_us = esp_timer_get_time();
//            break;
//        }
//
//    (If that code runs in the Wi-Fi callback, set a flag / queue the values and call motor_apply() from your
//     main loop instead: motor_apply() may block for MOTOR_DEAD_TIME_MS.)
//
// 2) Fail-safe: call this from your main loop every ~50 ms.
static void motor_failsafe_tick(void) {
    if (s_m_dir != 0 && esp_timer_get_time() - s_m_last_pkt_us > MOTOR_TIMEOUT_US) motor_apply(0, 0);
}
