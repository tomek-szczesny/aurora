

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/rmt_rx.h"
#include "driver/ledc.h"
#include <driver/i2c_master.h>
#include <math.h>

#define LED_GPIO   7
#define LEDC_TIMER LEDC_TIMER_0
#define LEDC_MODE  LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL LEDC_CHANNEL_0
#define LEDC_FREQ  19500     // Hz
#define LEDC_RES   LEDC_TIMER_12_BIT  
// Purposefully capped the maximum PWM (compared to LEDC_RES)
static const uint16_t LEDC_PWM_MAX = 3000;
static const uint16_t LEDC_PWM_HPOINT = (1 << 12) - 1;

#define GAMMA 2.2f

#define IR_RESOLUTION_HZ     1000000 // 1MHz resolution, 1 tick = 1us
#define IR_RX_GPIO_NUM       1
// Below are absolute and relative tolerance margins, the wider one is used.
#define IR_NEC_DECODE_MARGIN 200       // Tolerance for parsing RMT symbols into bit stream
#define IR_NEC_DECODE_MARGIN_R 0.1f    // Relative tolerance for parsing RMT symbols into bit stream

/**
 * @brief NEC timing spec
 */
#define NEC_LEADING_CODE_DURATION_0  9000
#define NEC_LEADING_CODE_DURATION_1  4500
#define NEC_PAYLOAD_ZERO_DURATION_0  560
#define NEC_PAYLOAD_ZERO_DURATION_1  560
#define NEC_PAYLOAD_ONE_DURATION_0   560
#define NEC_PAYLOAD_ONE_DURATION_1   1690
#define NEC_REPEAT_CODE_DURATION_0   9000
#define NEC_REPEAT_CODE_DURATION_1   2250

#define I2C_MASTER_SCL_IO 4
#define I2C_MASTER_SDA_IO 5
#define I2C_FREQ_HZ 400000
#define INA236_ADDR 0x40

#define INA236_CONFIG 0x00
#define INA236_CURRENT 0x01

static const char *TAG = "aurora";

/**
 * @brief Saving NEC decode results
 */
static uint16_t s_nec_code_address;
static uint16_t s_nec_code_command;

static float led_percent = 25;      // Perceived brightness, set by IR remote task
static float led_current;           // Instantaneous current, refreshed every 15ms, set by "read current" task
static float max_current;           // Set on startup or when the user asks for 100% brightness
SemaphoreHandle_t current_ready; // Current measurement semaphor

void set_brightness(float val) {
    if (val > 100) val = 100;
    if (val < 0) val = 0;

    // Gamma correction
    //led_pwm = (uint16_t) roundf(LEDC_PWM_MAX * powf(val/100, GAMMA));
    led_percent = val;
}

/**
 * @brief Check whether a duration is within expected range
 */
static inline bool nec_check_in_range(uint32_t signal_duration, uint32_t spec_duration)
{
    float margin = fmaxf(IR_NEC_DECODE_MARGIN, IR_NEC_DECODE_MARGIN_R * spec_duration);
    return (signal_duration < (spec_duration + margin)) &&
    (signal_duration > (spec_duration - margin));
}

/**
 * @brief Check whether a RMT symbol represents NEC logic zero
 */
static bool nec_parse_logic0(rmt_symbol_word_t *rmt_nec_symbols)
{
    return nec_check_in_range(rmt_nec_symbols->duration0, NEC_PAYLOAD_ZERO_DURATION_0) &&
    nec_check_in_range(rmt_nec_symbols->duration1, NEC_PAYLOAD_ZERO_DURATION_1);
}

/**
 * @brief Check whether a RMT symbol represents NEC logic one
 */
static bool nec_parse_logic1(rmt_symbol_word_t *rmt_nec_symbols)
{
    return nec_check_in_range(rmt_nec_symbols->duration0, NEC_PAYLOAD_ONE_DURATION_0) &&
    nec_check_in_range(rmt_nec_symbols->duration1, NEC_PAYLOAD_ONE_DURATION_1);
}

/**
 * @brief Decode RMT symbols into NEC address and command
 */
static bool nec_parse_frame(rmt_symbol_word_t *rmt_nec_symbols)
{
    rmt_symbol_word_t *cur = rmt_nec_symbols;
    uint16_t address = 0;
    uint16_t command = 0;
    bool valid_leading_code = nec_check_in_range(cur->duration0, NEC_LEADING_CODE_DURATION_0) &&
    nec_check_in_range(cur->duration1, NEC_LEADING_CODE_DURATION_1);
    if (!valid_leading_code) {
        return false;
    }
    cur++;
    for (int i = 0; i < 16; i++) {
        if (nec_parse_logic1(cur)) {
            address |= 1 << i;
        } else if (nec_parse_logic0(cur)) {
            address &= ~(1 << i);
        } else {
            return false;
        }
        cur++;
    }
    for (int i = 0; i < 16; i++) {
        if (nec_parse_logic1(cur)) {
            command |= 1 << i;
        } else if (nec_parse_logic0(cur)) {
            command &= ~(1 << i);
        } else {
            return false;
        }
        cur++;
    }
    // save address and command
    s_nec_code_address = address;
    s_nec_code_command = command;
    return true;
}

/**
 * @brief Check whether the RMT symbols represent NEC repeat code
 */
static bool nec_parse_frame_repeat(rmt_symbol_word_t *rmt_nec_symbols)
{
    return nec_check_in_range(rmt_nec_symbols->duration0, NEC_REPEAT_CODE_DURATION_0) &&
    nec_check_in_range(rmt_nec_symbols->duration1, NEC_REPEAT_CODE_DURATION_1);
}

static void nec_frame_debug(rmt_symbol_word_t *rmt_nec_symbols, size_t symbol_num) 
{
    printf("NEC frame start---\r\n");
    for (size_t i = 0; i < symbol_num; i++) {
        printf("{%d:%d},{%d:%d}\r\n", rmt_nec_symbols[i].level0, rmt_nec_symbols[i].duration0,
               rmt_nec_symbols[i].level1, rmt_nec_symbols[i].duration1);
    }
    printf("---NEC frame end: ");
}

/**
 * @brief Decode RMT symbols into NEC scan code and print the result
 */
static void parse_nec_frame(rmt_symbol_word_t *rmt_nec_symbols, size_t symbol_num)
{

    //nec_frame_debug(rmt_nec_symbols, symbol_num);

//  Legacy NEC frames used to have built-in redundancy, in which 8-bit address and 8-bit command were repeated with all bits flipped.
//  My remotes seem to follow this trend. The actual address and data are present in lower 8 bits of each.

    // decode RMT symbols
    switch (symbol_num) {
        case 34: // NEC normal frame
            if (nec_parse_frame(rmt_nec_symbols)) {
                s_nec_code_address &= (1 << 8) - 1;
                s_nec_code_command &= (1 << 8) - 1;
                printf("---NEC frame: Address=%03d, Command=%03d\n", s_nec_code_address, s_nec_code_command);
            } else return;
            break;
        case 2: // NEC repeat frame
            if (nec_parse_frame_repeat(rmt_nec_symbols)) {
                printf("(repeat)\n");
            } else return;
            break;
        default:
            // Too much of this spam..
            //printf("---NEC frame: Unknown :(\n");
            return;
    }
    switch(s_nec_code_command) {
        case 5: set_brightness(led_percent + 2); break;
        case 4: set_brightness(led_percent - 1.9); break;
        case 6: set_brightness(0); break;              // OFF
        case 7: set_brightness(25); break;           // ON
                                                  //
        case 9: set_brightness(12.5); break;
        case 8: set_brightness(25); break;
        case 10: set_brightness(37.5); break;
        case 11: set_brightness(50); break;

        case 13: set_brightness(62.5); break;
        case 12: set_brightness(75); break;
        case 14: set_brightness(87.5); break;
        case 15: set_brightness(100); break;
      
        case 17: set_brightness(1); break;
        case 16: set_brightness(2); break;
        case 18: set_brightness(4); break;
        case 19: set_brightness(8); break;
    }
}

static bool rmt_rx_done_callback(rmt_channel_handle_t channel, const rmt_rx_done_event_data_t *edata, void *user_data)
{
    BaseType_t high_task_wakeup = pdFALSE;
    QueueHandle_t receive_queue = (QueueHandle_t)user_data;
    // send the received RMT symbols to the parser task
    xQueueSendFromISR(receive_queue, edata, &high_task_wakeup);
    return high_task_wakeup == pdTRUE;
}

void task_ir_nec_rx(void *arg)
{
    ESP_LOGI(TAG, "create RMT RX channel");
    rmt_rx_channel_config_t rx_channel_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = IR_RESOLUTION_HZ,
        .mem_block_symbols = 64, // amount of RMT symbols that the channel can store at a time
        .gpio_num = IR_RX_GPIO_NUM,
    };
    rmt_channel_handle_t rx_channel = NULL;
    ESP_ERROR_CHECK(rmt_new_rx_channel(&rx_channel_cfg, &rx_channel));

    ESP_LOGI(TAG, "register RX done callback");
    QueueHandle_t receive_queue = xQueueCreate(1, sizeof(rmt_rx_done_event_data_t));
    assert(receive_queue);
    rmt_rx_event_callbacks_t cbs = {
        .on_recv_done = rmt_rx_done_callback,
    };
    ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(rx_channel, &cbs, receive_queue));

    // the following timing requirement is based on NEC protocol
    rmt_receive_config_t receive_config = {
        .signal_range_min_ns = 3000,     // the shortest duration for NEC signal is 560us, 1250ns < 560us, valid signal won't be treated as noise
        .signal_range_max_ns = 12000000, // the longest duration for NEC signal is 9000us, 12000000ns > 9000us, the receive won't stop early
    };

    ESP_LOGI(TAG, "enable RMT RX channel");
    ESP_ERROR_CHECK(rmt_enable(rx_channel));

    // save the received RMT symbols
    rmt_symbol_word_t raw_symbols[64]; // 64 symbols should be sufficient for a standard NEC frame
    rmt_rx_done_event_data_t rx_data;
    // ready to receive
    ESP_ERROR_CHECK(rmt_receive(rx_channel, raw_symbols, sizeof(raw_symbols), &receive_config));
    while (1) {
        // wait for RX done signal
        if (xQueueReceive(receive_queue, &rx_data, pdMS_TO_TICKS(1000)) == pdPASS) {
            // parse the receive symbols and print the result
            parse_nec_frame(rx_data.received_symbols, rx_data.num_symbols);
            // start receive again
            ESP_ERROR_CHECK(rmt_receive(rx_channel, raw_symbols, sizeof(raw_symbols), &receive_config));
        }
    }
}

void task_led_control(void *arg)
{
    int16_t led_pwm;
    // Sets maximum PWM to measure max current
    led_pwm = LEDC_PWM_MAX;
    ledc_set_duty_and_update(LEDC_MODE, LEDC_CHANNEL, led_pwm, LEDC_PWM_HPOINT);
    vTaskDelay(pdMS_TO_TICKS(200));
    max_current = led_current;

    //Then it proceeds to the desired brightness whatever it is

    while (1)
    {
        if (led_percent > 99.9) {
            led_pwm = LEDC_PWM_MAX;
            ledc_set_duty_and_update(LEDC_MODE, LEDC_CHANNEL, led_pwm, LEDC_PWM_HPOINT);
            xSemaphoreTake(current_ready, pdMS_TO_TICKS(100));
            xSemaphoreTake(current_ready, pdMS_TO_TICKS(100));
            max_current = led_current;
        }
        else if (led_percent < 0.1) {
            led_pwm = 0;
            ledc_set_duty_and_update(LEDC_MODE, LEDC_CHANNEL, led_pwm, LEDC_PWM_HPOINT);
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        else {
            float target_current = max_current * powf(led_percent/100, GAMMA);
            xSemaphoreTake(current_ready, pdMS_TO_TICKS(100));
            float lc = led_current;
            float err = (target_current - lc)/max_current;
            int16_t step = round(err * (LEDC_PWM_MAX >> 3));
            if (step == 0) step = 1;
            if (lc * 0.97 > target_current) led_pwm += step;
            if (lc * 1.03 < target_current) led_pwm += step;
            if (led_pwm < 0)                led_pwm = 0;        // Don't let it wrap around ffs..
            if (led_pwm > LEDC_PWM_MAX)     led_pwm = LEDC_PWM_MAX;
            ledc_set_duty_and_update(LEDC_MODE, LEDC_CHANNEL, (uint16_t) led_pwm, LEDC_PWM_HPOINT);
        }
    }
}


void read_current_task(void *pvParameters) {
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
    i2c_new_master_bus(&(i2c_master_bus_config_t){
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_io_num = I2C_MASTER_SDA_IO,
    }, &bus_handle);

    i2c_master_bus_add_device(bus_handle, &(i2c_device_config_t){
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = INA236_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    }, &dev_handle);

    uint8_t config[3];
    config[0] = 0x00;  // CONFIG register address
                       // 0100 001 110 110 101 = 0x41FD
                       // 4x averaging, maximum conversion time 4156us, 
                       // continuous shunt voltage measurement (no bus voltage)
    config[1] = 0x43;
    config[2] = 0xB5;

    i2c_master_transmit(dev_handle, config, 3, -1);

    vTaskDelay(pdMS_TO_TICKS(100)); // Wait for first conversion

    while (1) {
        uint8_t reg = INA236_CURRENT;
        uint8_t data[2];
        i2c_master_transmit_receive(dev_handle, &reg, 1, data, 2, -1);
        int16_t raw = (data[0] << 8) | data[1];
        float current_ma = (raw * 2.5f) / 20.0f; // 2.5uV/LSB ÷ 20mΩ
        //printf("Current: %.3f mA (raw: %d)\n", current_ma, raw);
        led_current = current_ma;
        xSemaphoreGive(current_ready);

        /*
        reg = 0x02;
        i2c_master_transmit_receive(dev_handle, &reg, 1, data, 2, -1);
        raw = (data[0] << 8) | data[1];
        float voltage = (raw * 0.0016f); // 1.6mV/LSB ÷ 20mΩ
        printf("Voltage: %.3f V (raw: %d)\n", voltage, raw);
*/
        vTaskDelay(pdMS_TO_TICKS(17));
    }
}



void app_main(void)
{
    current_ready = xSemaphoreCreateBinary();
    
    // Configure timer
    ledc_timer_config_t timer = {
        .duty_resolution = LEDC_RES,
        .freq_hz = LEDC_FREQ,
        .speed_mode = LEDC_MODE,
        .timer_num = LEDC_TIMER,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&timer);

    // Configure channel
    ledc_channel_config_t ch = {
        .gpio_num = LED_GPIO,
        .speed_mode = LEDC_MODE,
        .channel = LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER,
        .duty = 0,
        .hpoint = 0
    };
    ledc_channel_config(&ch);
    ledc_fade_func_install(0);

    ESP_LOGI(TAG, "LEDC timer and channel configured");

    set_brightness(25);

    xTaskCreate(read_current_task, "read_current", 2048, NULL, 5, NULL);
    xTaskCreate(task_led_control, "task_led_control", 2048, NULL, 5, NULL);
    xTaskCreate(task_ir_nec_rx, "task_ir_nec_rx", 2048, NULL, 5, NULL);
}

