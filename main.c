#include <stdio.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"

static const char *TAG = "FIRE_TRACKER";

/* ---------------- Pin Definitions ---------------- */
#define SCAN_SERVO_GPIO      GPIO_NUM_2     // flame sensor servo
#define PUMP_SERVO_GPIO      GPIO_NUM_1     // water gun servo
#define RELAY_GPIO           GPIO_NUM_7     // relay control
#define FLAME_ADC_CHANNEL    ADC_CHANNEL_7  // GPIO38 on ADC1

/* ---------------- Servo Settings ---------------- */
#define SERVO_FREQ_HZ        50
#define SERVO_RESOLUTION     LEDC_TIMER_14_BIT
#define SERVO_MIN_PULSE_US   500
#define SERVO_MAX_PULSE_US   2500

#define PAN_MIN              20
#define PAN_MAX              160

/* ---------------- Flame Settings ---------------- */
#define FLAME_THRESHOLD      2000   // tune this after testing

/* ---------------- Timing ---------------- */
#define SCAN_DELAY_MS        30
#define FLAME_HOLD_MS        100

static adc_oneshot_unit_handle_t adc_handle;

static int scan_angle = PAN_MIN;
static int scan_direction = 1;
static bool flame_detected = false;

/* ------------------------------------------------ */
/* Convert angle (0-180) to pulse width in us       */
/* ------------------------------------------------ */
static uint32_t angle_to_pulse_us(int angle)
{
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    return SERVO_MIN_PULSE_US +
           ((SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) * angle) / 180;
}

/* ------------------------------------------------ */
/* Convert pulse width to LEDC duty                 */
/* ------------------------------------------------ */
static uint32_t pulse_us_to_duty(uint32_t pulse_us)
{
    uint32_t max_duty = (1 << SERVO_RESOLUTION) - 1;
    uint32_t period_us = 1000000 / SERVO_FREQ_HZ;

    return (pulse_us * max_duty) / period_us;
}

/* ------------------------------------------------ */
/* Set servo angle                                  */
/* ------------------------------------------------ */
static void servo_write_angle(ledc_channel_t channel, int angle)
{
    uint32_t pulse_us = angle_to_pulse_us(angle);
    uint32_t duty = pulse_us_to_duty(pulse_us);

    ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
}

/* ------------------------------------------------ */
/* Initialize both servos using LEDC                */
/* ------------------------------------------------ */
static void servo_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = SERVO_RESOLUTION,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = SERVO_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&timer_cfg);

    ledc_channel_config_t scan_servo_cfg = {
        .gpio_num = SCAN_SERVO_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0
    };
    ledc_channel_config(&scan_servo_cfg);

    ledc_channel_config_t pump_servo_cfg = {
        .gpio_num = PUMP_SERVO_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_1,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0
    };
    ledc_channel_config(&pump_servo_cfg);
}

/* ------------------------------------------------ */
/* Initialize relay output                          */
/* ------------------------------------------------ */
static void relay_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << RELAY_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    gpio_set_level(RELAY_GPIO, 0);  // relay OFF initially
}

/* ------------------------------------------------ */
/* Initialize flame sensor ADC                      */
/* ------------------------------------------------ */
static void flame_sensor_init(void)
{
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };
    adc_oneshot_new_unit(&init_cfg, &adc_handle);

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };
    adc_oneshot_config_channel(adc_handle, FLAME_ADC_CHANNEL, &chan_cfg);
}

/* ------------------------------------------------ */
/* Read flame sensor raw ADC value                  */
/* ------------------------------------------------ */
static int flame_sensor_read(void)
{
    int value = 0;
    adc_oneshot_read(adc_handle, FLAME_ADC_CHANNEL, &value);
    return value;
}

/* ------------------------------------------------ */
/* Main                                             */
/* ------------------------------------------------ */
void app_main(void)
{
    ESP_LOGI(TAG, "Starting fire extinguisher system...");

    servo_init();
    relay_init();
    flame_sensor_init();

    /* Initial positions */
    servo_write_angle(LEDC_CHANNEL_0, scan_angle);                  // scanning servo
    servo_write_angle(LEDC_CHANNEL_1, (PAN_MIN + PAN_MAX) / 2);     // pump servo center

    ESP_LOGI(TAG, "System ready");

    while (1) {
        int reading = flame_sensor_read();

        if (reading > FLAME_THRESHOLD) {
            flame_detected = true;

            ESP_LOGI(TAG, "Flame detected at %d deg | ADC = %d", scan_angle, reading);

            /* Aim pump servo where flame was detected */
            servo_write_angle(LEDC_CHANNEL_1, scan_angle);

            /* Turn water pump ON through relay */
            gpio_set_level(RELAY_GPIO, 1);

            /* Hold scanner in place */
            vTaskDelay(pdMS_TO_TICKS(FLAME_HOLD_MS));
        } else {
            flame_detected = false;

            /* Turn water pump OFF */
            gpio_set_level(RELAY_GPIO, 0);

            /* Continue scanning */
            servo_write_angle(LEDC_CHANNEL_0, scan_angle);
            vTaskDelay(pdMS_TO_TICKS(SCAN_DELAY_MS));

            scan_angle += scan_direction;

            if (scan_angle >= PAN_MAX || scan_angle <= PAN_MIN) {
                scan_direction = -scan_direction;
            }
        }
    }
}