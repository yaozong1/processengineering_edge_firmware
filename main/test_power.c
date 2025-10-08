#include <stdio.h>
#include <inttypes.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "driver/adc.h"  // 回退到兼容v5.0.3的ADC驱动
#include "esp_adc_cal.h" // 回退到兼容的校准库
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "string.h"
#include "driver/twai.h"

// UART1 配置
#define EX_UART_NUM UART_NUM_2
#define BUF_SIZE (1024)

// 接收UART数据并使用ESP_LOGI打印
uint8_t uart_rx_buf[128];  // 缓冲区存储接收到的数据
size_t uart_rx_len = 0;    // 记录接收数据长度

// LED 和按钮控制引脚
#define LED_PIN_1 3    // IO3
#define LED_PIN_3 37   // IO37
#define BUTTON_PIN 0   // IO0
#define CHG_EN 4   // IO4

#define LED_PIN_EN_4V 16   // IO16
#define LED_PIN_EN_GPS 13  // IO13
#define LED_PIN_EN_3V3_LDO 4  // IO4
#define RS_EN 8  // IO8
#define LED_PIN_EN_GNSS 46  // IO46
#define LED_PIN_RST_GNSS 47  // IO47
#define QT_POWER_PIN 18   // IO18

// ADC 配置（使用兼容v5.0.3的驱动）
#define ADC1_CHANNEL ADC1_CHANNEL_0  // IO1 对应 ADC1_CHANNEL_0
#define NO_OF_SAMPLES 64  // 采样数

// CAN 配置
#define CAN_TX_PIN 40  // IO40 connected to TJA1051T TXD
#define CAN_RX_PIN 39  // IO39 connected to TJA1051T RXD
#define CAN_EN 41   // IO41

static esp_adc_cal_characteristics_t *adc_chars;

// 处理接收到的CAN消息
void can_message_handler(twai_message_t *message) {
    // 使用%03"PRIX32"处理uint32_t类型的CAN ID
    printf("CAN Received - ID: 0x%03"PRIX32", ", message->identifier);
    if (message->extd) {
        printf("Extended Frame, ");
    } else {
        printf("Standard Frame, ");
    }
    printf("Length: %d, Data: ", message->data_length_code);
    for (int i = 0; i < message->data_length_code; i++) {
        printf("%02X ", message->data[i]);
    }
    printf("\n");
}

// CAN接收任务
void can_receive_task(void *arg) {
    twai_message_t message;
    while (1) {
        if (twai_receive(&message, pdMS_TO_TICKS(100)) == ESP_OK) {
            can_message_handler(&message);
        }
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }
}

// 初始化CAN总线
void can_init() {
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();  // 500kbps
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    
    ESP_ERROR_CHECK(twai_driver_install(&g_config, &t_config, &f_config));
    ESP_LOGI("CAN", "Driver installed");
    
    ESP_ERROR_CHECK(twai_start());
    ESP_LOGI("CAN", "Driver started");
}

// 发送CAN消息
void can_send_message(uint32_t identifier, uint8_t *data, uint8_t length) {
    twai_message_t message;
    message.identifier = identifier;
    message.extd = 0;  // 标准帧 (11-bit ID)
    message.data_length_code = length;
    for(int i = 0; i < length; i++) {
        message.data[i] = data[i];
    }
    
    if (twai_transmit(&message, pdMS_TO_TICKS(1000)) == ESP_OK) {
        ESP_LOGI("CAN", "Message queued for transmission");
    } else {
        ESP_LOGE("CAN", "Failed to queue message for transmission");
    }
}

void app_main(void)
{
    // 初始化 UART1
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    ESP_ERROR_CHECK(uart_driver_install(EX_UART_NUM, BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(EX_UART_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(EX_UART_NUM, 10, 9, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // GPIO 初始化
    gpio_set_direction(LED_PIN_1, GPIO_MODE_OUTPUT);
    gpio_set_direction(LED_PIN_3, GPIO_MODE_OUTPUT);
    gpio_set_direction(CHG_EN, GPIO_MODE_OUTPUT);

    gpio_set_direction(BUTTON_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(BUTTON_PIN, GPIO_PULLUP_ONLY);

    gpio_set_direction(QT_POWER_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(QT_POWER_PIN, 0);

    gpio_set_direction(LED_PIN_EN_4V, GPIO_MODE_OUTPUT);
    gpio_set_direction(LED_PIN_EN_GPS, GPIO_MODE_OUTPUT);
    gpio_set_direction(LED_PIN_EN_3V3_LDO, GPIO_MODE_OUTPUT);

    gpio_set_direction(CAN_EN, GPIO_MODE_OUTPUT);

    gpio_reset_pin(LED_PIN_EN_GNSS);
    gpio_set_direction(LED_PIN_EN_GNSS, GPIO_MODE_OUTPUT);
    gpio_pullup_dis(LED_PIN_EN_GNSS);
    gpio_pulldown_dis(LED_PIN_EN_GNSS);

    gpio_set_direction(LED_PIN_EN_GNSS, GPIO_MODE_OUTPUT);
    gpio_set_direction(LED_PIN_RST_GNSS, GPIO_MODE_OUTPUT);
    gpio_set_direction(RS_EN, GPIO_MODE_OUTPUT);

    // 初始化GPIO电平
    gpio_set_level(LED_PIN_EN_4V, 1);
    gpio_set_level(LED_PIN_EN_GPS, 1);
    gpio_set_level(LED_PIN_EN_3V3_LDO, 1);
    gpio_set_level(LED_PIN_EN_GNSS, 1);
    gpio_set_level(LED_PIN_RST_GNSS, 0);
    gpio_set_level(RS_EN, 1);
    gpio_set_level(CHG_EN, 1);
    gpio_set_level(CAN_EN, 1);

    ESP_LOGI("UART", "UART1 initialized at 115200 baud");

    // 初始化 ADC（使用兼容v5.0.3的旧驱动）
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(ADC1_CHANNEL, ADC_ATTEN_DB_11);
    adc_chars = calloc(1, sizeof(esp_adc_cal_characteristics_t));
    esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_11, ADC_WIDTH_BIT_12, 1100, adc_chars);

    // 初始化CAN总线
    can_init();

    // 创建CAN接收任务
    xTaskCreate(
        can_receive_task,    // 任务函数
        "can_rx_task",       // 任务名称
        4096,                // 任务栈大小
        NULL,                // 传递给任务的参数
        5,                   // 任务优先级
        NULL                 // 任务句柄
    );

    uint8_t data;
    uint32_t counter = 0;

    while (1) {
        // 读取 ADC 值
        uint32_t adc_reading = 0;
        for (int i = 0; i < NO_OF_SAMPLES; i++) {
            adc_reading += adc1_get_raw(ADC1_CHANNEL);
        }
        adc_reading /= NO_OF_SAMPLES;
        uint32_t voltage = esp_adc_cal_raw_to_voltage(adc_reading, adc_chars);
        
        // 修正格式符：移除%与lu之间的空格
        ESP_LOGI("ADC", "Raw: %lu, Voltage: %lu mV", 
                 (unsigned long)adc_reading, 
                 (unsigned long)voltage);

        // 检测按键是否按下
        if (gpio_get_level(BUTTON_PIN) == 0) {
            gpio_set_level(LED_PIN_1, 1);
            gpio_set_level(LED_PIN_3, 1);
            ESP_LOGI("MODEM", "Turn on the modem");

            gpio_set_level(QT_POWER_PIN, 0);
            vTaskDelay(100 / portTICK_PERIOD_MS);
            gpio_set_level(QT_POWER_PIN, 1);
            vTaskDelay(2000 / portTICK_PERIOD_MS);
            gpio_set_level(QT_POWER_PIN, 0);
            
            // 发送CAN消息
            uint8_t can_data[8] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
            can_send_message(0x123, can_data, 8);
        } else {
            gpio_set_level(LED_PIN_1, 1);
            gpio_set_level(LED_PIN_3, 0);
            vTaskDelay(1000 / portTICK_PERIOD_MS);
            gpio_set_level(LED_PIN_1, 0);
            gpio_set_level(LED_PIN_3, 1);
            vTaskDelay(1000 / portTICK_PERIOD_MS);

            uart_write_bytes(EX_UART_NUM, "TTCTTCTTCTTCTTCTTCTTCTTCTTCTTCTTCTTCttcttcttcttc\n", 50);
            
            // 定期发送CAN消息
            if (counter % 3 == 0) {
                uint8_t can_data[8] = {counter, counter+1, counter+2, counter+3, 
                                      counter+4, counter+5, counter+6, counter+7};
                can_send_message(0x456, can_data, 8);
            }
            counter++;
        }

        // 接收UART数据并打印
// 逐个字节接收数据
while (uart_read_bytes(EX_UART_NUM, &data, 1, 0) == 1) {
    // 将数据存入缓冲区，遇到换行符或缓冲区满则打印
    if (data == '\n' || uart_rx_len >= sizeof(uart_rx_buf) - 1) {
        uart_rx_buf[uart_rx_len] = '\0';  // 添加字符串结束符
        ESP_LOGI("RS485", "received: %s", uart_rx_buf);
        uart_rx_len = 0;  // 重置缓冲区
    } else {
        uart_rx_buf[uart_rx_len++] = data;
    }
}

        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
}