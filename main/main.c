
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "ELEVATOR";

// Task 1: Elevator status
void elevator_status_task(void *pvParameters)
{
    while (1)
    {
        ESP_LOGI(TAG, "Elevator System: READY");
        ESP_LOGI(TAG, "Current State: IDLE");

        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

// Task 2: Simulate elevator movement
void floor_counter_task(void *pvParameters)
{
    int current_floor = 1;

    while (1)
    {
        ESP_LOGI(TAG, "Current Floor: %d", current_floor);

        current_floor++;

        if (current_floor > 4)
        {
            current_floor = 1;
            ESP_LOGI(TAG, "Simulation restarting...");
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

// Main application
void app_main(void)
{
    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, "SMART ELEVATOR SYSTEM STARTING");
    ESP_LOGI(TAG, "ESP32 + FreeRTOS");
    ESP_LOGI(TAG, "================================");

    // Create elevator status task
    BaseType_t status_result = xTaskCreate(
        elevator_status_task,
        "elevator_status",
        3072,
        NULL,
        2,
        NULL
    );

    // Create floor counter task
    BaseType_t counter_result = xTaskCreate(
        floor_counter_task,
        "floor_counter",
        3072,
        NULL,
        1,
        NULL
    );

    if (status_result != pdPASS || counter_result != pdPASS)
    {
        ESP_LOGE(TAG, "ERROR: Failed to create FreeRTOS tasks!");
    }
    else
    {
        ESP_LOGI(TAG, "Both FreeRTOS tasks created successfully.");
    }
}
