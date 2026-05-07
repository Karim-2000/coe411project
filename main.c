#include <stdio.h>
#include <stdbool.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_rom_sys.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/i2c.h"

/* ===================== Pin Mapping ===================== */

#define SERVO_PIN       GPIO_NUM_18
#define PILL_BTN_PIN    GPIO_NUM_27

#define GREEN_LED_PIN   GPIO_NUM_25
#define YELLOW_LED_PIN  GPIO_NUM_26
#define RED_LED_PIN     GPIO_NUM_14
#define BUZZER_PIN      GPIO_NUM_12

/* LCD I2C pins */
#define I2C_MASTER_SCL_IO      22
#define I2C_MASTER_SDA_IO      21
#define I2C_MASTER_NUM         I2C_NUM_0
#define I2C_MASTER_FREQ_HZ     100000

#define LCD_ADDR               0x27
#define LCD_BACKLIGHT          0x08
#define LCD_ENABLE             0x04
#define LCD_RS                 0x01

/* Servo PWM settings */
#define SERVO_FREQ_HZ       50
#define LEDC_TIMER          LEDC_TIMER_0
#define LEDC_MODE           LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL        LEDC_CHANNEL_0
#define LEDC_DUTY_RES       LEDC_TIMER_16_BIT

/* FreeRTOS objects */
static QueueHandle_t q_DispenseTrigger;
static QueueHandle_t q_Telemetry;
static SemaphoreHandle_t sem_PillDetected;
static SemaphoreHandle_t lcdMutex;

/* Tags */
static const char *TAG_MAIN = "MAIN";
static const char *TAG_TIME = "TIMEKEEPING";
static const char *TAG_DISP = "DISPENSE";
static const char *TAG_COMM = "COMMS";

/* Data structures */
typedef struct {
    int slot_id;
} DispenseCommand;

typedef struct {
    char message[80];
} TelemetryEvent;

/* ===================== LCD Driver ===================== */

static esp_err_t lcd_i2c_write(uint8_t data)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (LCD_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, data, true);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    return ret;
}

static void lcd_pulse_enable(uint8_t data)
{
    lcd_i2c_write(data | LCD_ENABLE);
    esp_rom_delay_us(1);
    lcd_i2c_write(data & ~LCD_ENABLE);
    esp_rom_delay_us(50);
}

static void lcd_send_nibble(uint8_t nibble, uint8_t mode)
{
    uint8_t data = (nibble & 0xF0) | LCD_BACKLIGHT | mode;
    lcd_i2c_write(data);
    lcd_pulse_enable(data);
}

static void lcd_send_byte(uint8_t value, uint8_t mode)
{
    lcd_send_nibble(value & 0xF0, mode);
    lcd_send_nibble((value << 4) & 0xF0, mode);
}

static void lcd_command(uint8_t cmd)
{
    lcd_send_byte(cmd, 0);
    vTaskDelay(pdMS_TO_TICKS(2));
}

static void lcd_data(uint8_t data)
{
    lcd_send_byte(data, LCD_RS);
}

static void lcd_clear(void)
{
    lcd_command(0x01);
    vTaskDelay(pdMS_TO_TICKS(2));
}

static void lcd_set_cursor(uint8_t col, uint8_t row)
{
    uint8_t row_offsets[] = {0x00, 0x40};
    lcd_command(0x80 | (col + row_offsets[row]));
}

static void lcd_print_padded(const char *text)
{
    for (int i = 0; i < 16; i++) {
        if (text[i] == '\0') {
            for (; i < 16; i++) {
                lcd_data(' ');
            }
            break;
        } else {
            lcd_data((uint8_t)text[i]);
        }
    }
}

static void lcd_display(const char *line1, const char *line2)
{
    if (xSemaphoreTake(lcdMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        lcd_set_cursor(0, 0);
        lcd_print_padded(line1);

        lcd_set_cursor(0, 1);
        lcd_print_padded(line2);

        xSemaphoreGive(lcdMutex);
    }
}

static void i2c_master_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ
    };

    i2c_param_config(I2C_MASTER_NUM, &conf);
    i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

static void lcd_init(void)
{
    vTaskDelay(pdMS_TO_TICKS(50));

    lcd_send_nibble(0x30, 0);
    vTaskDelay(pdMS_TO_TICKS(5));
    lcd_send_nibble(0x30, 0);
    esp_rom_delay_us(150);
    lcd_send_nibble(0x30, 0);
    lcd_send_nibble(0x20, 0);

    lcd_command(0x28); // 4-bit mode, 2 lines
    lcd_command(0x0C); // display ON, cursor OFF
    lcd_command(0x06); // entry mode
    lcd_clear();
}

/* ===================== Helper Functions ===================== */

static void send_telemetry(const char *msg)
{
    TelemetryEvent event;
    snprintf(event.message, sizeof(event.message), "%s", msg);
    xQueueSend(q_Telemetry, &event, portMAX_DELAY);
}

static uint32_t pulse_us_to_duty(uint32_t pulse_us)
{
    uint32_t max_duty = (1 << LEDC_DUTY_RES) - 1;
    uint32_t period_us = 1000000 / SERVO_FREQ_HZ;
    return (pulse_us * max_duty) / period_us;
}

static void servo_set_pulse(uint32_t pulse_us)
{
    uint32_t duty = pulse_us_to_duty(pulse_us);
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, duty);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
}

static void servo_set_angle(int angle)
{
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    uint32_t pulse_us = 500 + ((angle * 2000) / 180);
    servo_set_pulse(pulse_us);

    ESP_LOGI(TAG_DISP, "Servo angle set to %d degrees", angle);
}

static void set_all_outputs_off(void)
{
    gpio_set_level(GREEN_LED_PIN, 0);
    gpio_set_level(YELLOW_LED_PIN, 0);
    gpio_set_level(RED_LED_PIN, 0);
    gpio_set_level(BUZZER_PIN, 0);
}

static void show_processing(void)
{
    set_all_outputs_off();
    gpio_set_level(YELLOW_LED_PIN, 1);
}

static void show_success(void)
{
    set_all_outputs_off();
    gpio_set_level(GREEN_LED_PIN, 1);
}

static void show_error(void)
{
    set_all_outputs_off();
    gpio_set_level(RED_LED_PIN, 1);
    gpio_set_level(BUZZER_PIN, 1);
}

/* ===================== Pill Sensor ISR ===================== */

static void IRAM_ATTR pill_sensor_isr_handler(void *arg)
{
    BaseType_t higher_priority_task_woken = pdFALSE;

    xSemaphoreGiveFromISR(sem_PillDetected, &higher_priority_task_woken);

    if (higher_priority_task_woken) {
        portYIELD_FROM_ISR();
    }
}

/* ===================== Hardware Initialization ===================== */

static void init_gpio(void)
{
    gpio_config_t output_conf = {
        .pin_bit_mask = (1ULL << GREEN_LED_PIN) |
                        (1ULL << YELLOW_LED_PIN) |
                        (1ULL << RED_LED_PIN) |
                        (1ULL << BUZZER_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&output_conf);

    gpio_config_t input_conf = {
        .pin_bit_mask = (1ULL << PILL_BTN_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE
    };
    gpio_config(&input_conf);

    set_all_outputs_off();

    gpio_install_isr_service(0);
    gpio_isr_handler_add(PILL_BTN_PIN, pill_sensor_isr_handler, NULL);
}

static void init_servo_pwm(void)
{
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_MODE,
        .timer_num = LEDC_TIMER,
        .duty_resolution = LEDC_DUTY_RES,
        .freq_hz = SERVO_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer);

    ledc_channel_config_t ledc_channel = {
        .gpio_num = SERVO_PIN,
        .speed_mode = LEDC_MODE,
        .channel = LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER,
        .duty = 0,
        .hpoint = 0
    };
    ledc_channel_config(&ledc_channel);

    servo_set_angle(0);
}

/* ===================== Task: Timekeeping ===================== */

static void task_timekeeping(void *pvParameters)
{
    int slot = 1;

    while (1) {
        for (int remaining = 10; remaining > 0; remaining--) {
            char line2[17];
            snprintf(line2, sizeof(line2), "Next in %02d sec", remaining);

            ESP_LOGI(TAG_TIME, "Schedule check: next dose in %d seconds", remaining);
            lcd_display("System Ready", line2);

            vTaskDelay(pdMS_TO_TICKS(1000));
        }

        DispenseCommand cmd;
        cmd.slot_id = slot;

        ESP_LOGI(TAG_TIME, "Schedule matched. Triggering slot %d", slot);
        lcd_display("Schedule Match", "Starting dose");

        xQueueSend(q_DispenseTrigger, &cmd, portMAX_DELAY);

        slot++;
        if (slot > 3) {
            slot = 1;
        }
    }
}

/* ===================== Task: Dispense ===================== */

static bool wait_for_pill_detection(int timeout_ms)
{
    xSemaphoreTake(sem_PillDetected, 0);

    ESP_LOGI(TAG_DISP, "Waiting for pill detection for %d ms", timeout_ms);
    lcd_display("Sensor Active", "Press pill btn");

    if (xSemaphoreTake(sem_PillDetected, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
        ESP_LOGI(TAG_DISP, "Pill detected");
        return true;
    }

    ESP_LOGW(TAG_DISP, "No pill detected");
    return false;
}

static void task_dispense(void *pvParameters)
{
    DispenseCommand cmd;

    while (1) {
        xQueueReceive(q_DispenseTrigger, &cmd, portMAX_DELAY);

        ESP_LOGI(TAG_DISP, "Dispense command received for slot %d", cmd.slot_id);

        show_processing();

        char lcd_line2[17];
        snprintf(lcd_line2, sizeof(lcd_line2), "Slot %d", cmd.slot_id);
        lcd_display("Dispensing", lcd_line2);

        send_telemetry("{\"evt\":\"DISPENSING\"}");

        servo_set_angle(90);
        vTaskDelay(pdMS_TO_TICKS(800));
        servo_set_angle(0);

        bool pill_detected = wait_for_pill_detection(2000);

        if (pill_detected) {
            show_success();

            char msg[80];
            snprintf(msg, sizeof(msg), "{\"evt\":\"OK\",\"slot\":%d}", cmd.slot_id);
            send_telemetry(msg);

            lcd_display("Pill Detected", "Dose Success");

            vTaskDelay(pdMS_TO_TICKS(2000));
            set_all_outputs_off();
            continue;
        }

        ESP_LOGW(TAG_DISP, "Retrying dispense");
        send_telemetry("{\"evt\":\"RETRY\"}");

        lcd_display("No Pill Found", "Retrying...");

        servo_set_angle(60);
        vTaskDelay(pdMS_TO_TICKS(300));
        servo_set_angle(110);
        vTaskDelay(pdMS_TO_TICKS(300));
        servo_set_angle(0);

        pill_detected = wait_for_pill_detection(2000);

        if (pill_detected) {
            show_success();

            char msg[80];
            snprintf(msg, sizeof(msg), "{\"evt\":\"RETRY_OK\",\"slot\":%d}", cmd.slot_id);
            send_telemetry(msg);

            lcd_display("Retry Success", "Dose OK");

            vTaskDelay(pdMS_TO_TICKS(2000));
            set_all_outputs_off();
        } else {
            show_error();

            char msg[80];
            snprintf(msg, sizeof(msg), "{\"evt\":\"REFILL\",\"slot\":%d}", cmd.slot_id);
            send_telemetry(msg);

            ESP_LOGE(TAG_DISP, "Dispense failed. Refill needed.");

            lcd_display("Refill Needed", "Jam or Empty");

            vTaskDelay(pdMS_TO_TICKS(3000));
            set_all_outputs_off();
        }
    }
}

/* ===================== Task: Comms ===================== */

static void task_comms(void *pvParameters)
{
    TelemetryEvent event;

    while (1) {
        xQueueReceive(q_Telemetry, &event, portMAX_DELAY);

        ESP_LOGI(TAG_COMM, "MQTT publish simulated: %s", event.message);
        printf("CLOUD EVENT: %s\n", event.message);
        fflush(stdout);
    }
}

/* ===================== Main ===================== */

void app_main(void)
{
    ESP_LOGI(TAG_MAIN, "Starting ESP32 Smart Medication Dispenser Simulation");

    q_DispenseTrigger = xQueueCreate(5, sizeof(DispenseCommand));
    q_Telemetry = xQueueCreate(10, sizeof(TelemetryEvent));
    sem_PillDetected = xSemaphoreCreateBinary();
    lcdMutex = xSemaphoreCreateMutex();

    if (q_DispenseTrigger == NULL ||
        q_Telemetry == NULL ||
        sem_PillDetected == NULL ||
        lcdMutex == NULL) {
        ESP_LOGE(TAG_MAIN, "Failed to create FreeRTOS objects");
        return;
    }

    init_gpio();
    init_servo_pwm();

    i2c_master_init();
    lcd_init();

    lcd_display("Smart Medicine", "System Booting");
    vTaskDelay(pdMS_TO_TICKS(1500));

    xTaskCreate(task_timekeeping, "Task_Timekeeping", 4096, NULL, 3, NULL);
    xTaskCreate(task_dispense, "Task_Dispense", 4096, NULL, 3, NULL);
    xTaskCreate(task_comms, "Task_Comms", 4096, NULL, 2, NULL);

    lcd_display("Smart Medicine", "System Ready");

    ESP_LOGI(TAG_MAIN, "All tasks created successfully");
}