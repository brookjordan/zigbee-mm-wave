#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"
#include <math.h>
#include <string.h>

#define TAG "LD2450_BASIC"
#define UART_NUM UART_NUM_1
#define TXD_PIN 4
#define RXD_PIN 5
#define BUF_SIZE 1024

typedef struct {
    bool has_target;
    uint8_t target_count;
    uint16_t target1_x, target1_y, target1_speed;
    uint16_t target2_x, target2_y, target2_speed;
    uint16_t target3_x, target3_y, target3_speed;
} ld2450_data_t;

static ld2450_data_t radar_data = {0};

static void uart_init() {
    uart_config_t uart_config = {
        .baud_rate = 256000,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_driver_install(UART_NUM, BUF_SIZE * 2, 0, 0, NULL, 0);
    uart_param_config(UART_NUM, &uart_config);
    uart_set_pin(UART_NUM, TXD_PIN, RXD_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

// ESPHome-based coordinate decoding
static int16_t decode_coordinate(uint8_t low_byte, uint8_t high_byte) {
    int16_t coordinate = (high_byte & 0x7F) << 8 | low_byte;
    if ((high_byte & 0x80) == 0) {
        coordinate = -coordinate;
    }
    return coordinate;  // mm
}

static int16_t decode_speed(uint8_t low_byte, uint8_t high_byte) {
    int16_t speed = (high_byte & 0x7F) << 8 | low_byte;
    if ((high_byte & 0x80) == 0) {
        speed = -speed;
    }
    return speed * 10;  // mm/s
}

static void parse_ld2450_frame(uint8_t* data, int len) {
    // Look for complete frame: AA FF 03 00 ... 55 CC (minimum 30 bytes)
    for (int i = 0; i <= len - 30; i++) {
        // Check for data frame header: AA FF 03 00
        if (data[i] == 0xAA && data[i+1] == 0xFF && 
            data[i+2] == 0x03 && data[i+3] == 0x00) {
            
            // Check for footer at correct position (29 bytes from header)
            if (data[i+28] == 0x55 && data[i+29] == 0xCC) {
                printf("Valid LD2450 frame found at offset %d\n", i);
                
                radar_data.target_count = 0;
                
                // Parse 3 targets (8 bytes each, starting at offset i+4)
                for (int t = 0; t < 3; t++) {
                    int offset = i + 4 + (t * 8);
                    
                    // Decode coordinates using ESPHome method
                    int16_t x = decode_coordinate(data[offset], data[offset+1]);
                    int16_t y = decode_coordinate(data[offset+2], data[offset+3]);
                    int16_t speed = decode_speed(data[offset+4], data[offset+5]);
                    uint16_t resolution = (data[offset+7] << 8) | data[offset+6];
                    
                    // Calculate distance
                    uint16_t distance = (uint16_t)sqrt(x*x + y*y);
                    
                    // Only count targets with valid distance
                    if (distance > 0) {
                        radar_data.target_count++;
                        printf("Target %d: X=%dmm, Y=%dmm, Speed=%dmm/s, Dist=%dmm\n", 
                               t+1, x, y, speed, distance);
                        
                        if (t == 0) {
                            radar_data.target1_x = x;
                            radar_data.target1_y = y;
                            radar_data.target1_speed = speed;
                        } else if (t == 1) {
                            radar_data.target2_x = x;
                            radar_data.target2_y = y;
                            radar_data.target2_speed = speed;
                        } else if (t == 2) {
                            radar_data.target3_x = x;
                            radar_data.target3_y = y;
                            radar_data.target3_speed = speed;
                        }
                    }
                }
                
                radar_data.has_target = radar_data.target_count > 0;
                printf("=== Total targets: %d ===\n\n", radar_data.target_count);
                return; // Found and parsed frame
            }
        }
    }
}

static void radar_task(void *pvParameters) {
    uint8_t data[BUF_SIZE];
    int no_data_count = 0;
    
    printf("Radar task started, waiting for LD2450 data...\n");
    
    while (1) {
        int len = uart_read_bytes(UART_NUM, data, BUF_SIZE, 100 / portTICK_PERIOD_MS);
        if (len > 0) {
            printf("Received %d bytes from LD2450\n", len);
            
            // Print first 32 bytes as hex for debugging
            printf("First 32 bytes: ");
            for (int i = 0; i < (len > 32 ? 32 : len); i++) {
                printf("%02X ", data[i]);
            }
            printf("\n");
            
            parse_ld2450_frame(data, len);
            no_data_count = 0;
        } else {
            no_data_count++;
            if (no_data_count % 100 == 0) {
                printf("No LD2450 data received (check wiring)\n");
            }
        }
        vTaskDelay(50 / portTICK_PERIOD_MS);
    }
}

void app_main() {
    printf("\n\n=== ESP32-H2 LD2450 Starting ===\n");
    ESP_LOGI(TAG, "Starting LD2450 Basic Reader");
    
    printf("Initializing UART on GPIO4(TX) and GPIO5(RX)...\n");
    uart_init();
    ESP_LOGI(TAG, "UART initialized");
    
    printf("Creating radar task...\n");
    xTaskCreate(radar_task, "radar_task", 4096, NULL, 5, NULL);
    
    ESP_LOGI(TAG, "LD2450 initialized, monitoring UART...");
    printf("=== Setup complete, waiting for LD2450 data ===\n\n");
    
    // Main loop with heartbeat
    int counter = 0;
    while(1) {
        vTaskDelay(5000 / portTICK_PERIOD_MS);
        printf("Heartbeat %d - ESP32-H2 running...\n", ++counter);
    }
}