
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"

// =================================================
// 1. HARDWARE CONFIGURATION
// =================================================

// Floor buttons
#define BUTTON_1 GPIO_NUM_32
#define BUTTON_2 GPIO_NUM_33
#define BUTTON_3 GPIO_NUM_25

// Floor LEDs
#define LED_1 GPIO_NUM_21
#define LED_2 GPIO_NUM_22
#define LED_3 GPIO_NUM_23

// 1602A LCD (4-bit parallel mode)
#define LCD_RS GPIO_NUM_16   // ESP32 RX2
#define LCD_E  GPIO_NUM_17   // ESP32 TX2
#define LCD_D4 GPIO_NUM_18
#define LCD_D5 GPIO_NUM_19
#define LCD_D6 GPIO_NUM_26
#define LCD_D7 GPIO_NUM_27

static const char *TAG = "ELEVATOR";

// =================================================
// 2. SDF CONFIGURATION
// =================================================

#define LOAD_SAMPLE_COUNT 4

// Academic simulation values
#define LOAD_LIMIT_KG 300
#define SIMULATED_LOAD_KG 120

#define SAMPLE_INTERVAL_MS 500
#define OVERLOAD_RETRY_MS 2000

static bool overload_detected = false;
static int average_load = 0;

// =================================================
// 3. FREERTOS QUEUES
// =================================================

static QueueHandle_t button_queue;
static QueueHandle_t request_queue;

// =================================================
// 4. ELEVATOR FSM
// =================================================

typedef enum
{
    IDLE,
    MOVING_UP,
    MOVING_DOWN,
    DOOR_OPENING,
    DOOR_OPEN,
    DOOR_CLOSING,
    EMERGENCY

} ElevatorState;

static ElevatorState elevator_state = IDLE;

static int current_floor = 1;
static int destination_floor = 0;
static bool lcd_ready = false;

// =================================================
// 5. PETRI NET PLACES
// =================================================

// P0 = Elevator available
// P1 = Floor 1 request pending
// P2 = Floor 2 request pending
// P3 = Floor 3 request pending
// P4 = Elevator busy
// P5 = Completed service counter

static uint8_t pending_requests = 0;

static bool car_available = true;

static uint32_t served_count = 0;

// =================================================
// 6. FSM STATE NAMES
// =================================================

// =================================================
// LCD DRIVER: 1602A / HD44780, 4-BIT MODE
// =================================================

static void lcd_pulse_enable(void)
{
    gpio_set_level(LCD_E, 1);
    esp_rom_delay_us(2);
    gpio_set_level(LCD_E, 0);
    esp_rom_delay_us(50);
}

static void lcd_write_nibble(uint8_t nibble)
{
    // Put the four data bits on the LCD data pins.
    gpio_set_level(LCD_D4, (nibble >> 0) & 1);
    gpio_set_level(LCD_D5, (nibble >> 1) & 1);
    gpio_set_level(LCD_D6, (nibble >> 2) & 1);
    gpio_set_level(LCD_D7, (nibble >> 3) & 1);

    // Allow the data lines to settle before the LCD reads them.
    esp_rom_delay_us(1);

    lcd_pulse_enable();
}

static void lcd_send(uint8_t value, bool is_data)
{
    gpio_set_level(LCD_RS, is_data ? 1 : 0);
    lcd_write_nibble(value >> 4);
    lcd_write_nibble(value & 0x0F);
}

static void lcd_command(uint8_t command)
{
    lcd_send(command, false);
    if (command == 0x01 || command == 0x02)
        vTaskDelay(pdMS_TO_TICKS(2));
    else
        esp_rom_delay_us(50);
}

static void lcd_data(uint8_t data)
{
    lcd_send(data, true);
    esp_rom_delay_us(50);
}

static void lcd_write_line(uint8_t row, const char *text)
{
    char line[17];
    size_t length = strlen(text);
    if (length > 16)
        length = 16;

    memset(line, ' ', 16);
    memcpy(line, text, length);
    line[16] = '\0';

    lcd_command(row == 0 ? 0x80 : 0xC0);
    for (int i = 0; i < 16; i++)
        lcd_data((uint8_t)line[i]);
}

static void lcd_init(void)
{
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(LCD_RS, 0);
    gpio_set_level(LCD_E, 0);

    // HD44780 initialization sequence: enter 4-bit mode
    lcd_write_nibble(0x03);
    vTaskDelay(pdMS_TO_TICKS(5));
    lcd_write_nibble(0x03);
    esp_rom_delay_us(150);
    lcd_write_nibble(0x03);
    esp_rom_delay_us(150);
    lcd_write_nibble(0x02);

    lcd_command(0x28); // 4-bit, 2 lines, 5x8 font
    lcd_command(0x08); // Display off during setup
    lcd_command(0x01); // Clear display
    lcd_command(0x06); // Increment cursor, no shift
    lcd_command(0x0C); // Display on, cursor off
}

// =================================================
// FSM STATE NAMES
// =================================================

static const char *state_name(ElevatorState state)
{
    switch (state)
    {
        case IDLE: return "IDLE";
        case MOVING_UP: return "MOVING_UP";
        case MOVING_DOWN: return "MOVING_DOWN";
        case DOOR_OPENING: return "DOOR_OPENING";
        case DOOR_OPEN: return "DOOR_OPEN";
        case DOOR_CLOSING: return "DOOR_CLOSING";
        case EMERGENCY: return "EMERGENCY";
        default: return "UNKNOWN";
    }
}

static void lcd_refresh(const char *status_override)
{
    if (!lcd_ready)
        return;

    char first_line[17];
    char second_line[17];

    if (destination_floor >= 1 && destination_floor <= 3)
        snprintf(first_line, sizeof(first_line), "FLOOR:%d DEST:%d",
                 current_floor, destination_floor);
    else
        snprintf(first_line, sizeof(first_line), "FLOOR:%d DEST:--",
                 current_floor);

    if (status_override != NULL)
        snprintf(second_line, sizeof(second_line), "%s", status_override);
    else
    {
        switch (elevator_state)
        {
            case IDLE:         snprintf(second_line, sizeof(second_line), "IDLE"); break;
            case MOVING_UP:    snprintf(second_line, sizeof(second_line), "MOVING UP"); break;
            case MOVING_DOWN:  snprintf(second_line, sizeof(second_line), "MOVING DOWN"); break;
            case DOOR_OPENING: snprintf(second_line, sizeof(second_line), "DOOR OPENING"); break;
            case DOOR_OPEN:    snprintf(second_line, sizeof(second_line), "DOOR OPEN"); break;
            case DOOR_CLOSING: snprintf(second_line, sizeof(second_line), "DOOR CLOSING"); break;
            case EMERGENCY:    snprintf(second_line, sizeof(second_line), "EMERGENCY"); break;
            default:           snprintf(second_line, sizeof(second_line), "UNKNOWN"); break;
        }
    }

    lcd_write_line(0, first_line);
    lcd_write_line(1, second_line);
}

static void change_state(ElevatorState new_state)
{
    elevator_state = new_state;

    ESP_LOGI(TAG, "FSM STATE: %s",
             state_name(elevator_state));

    lcd_refresh(NULL);
}

// =================================================
// 7. LED CONTROL
// =================================================

static void update_floor_leds(void)
{
    gpio_set_level(LED_1, current_floor == 1);
    gpio_set_level(LED_2, current_floor == 2);
    gpio_set_level(LED_3, current_floor == 3);

    lcd_refresh(NULL);
}

// =================================================
// 8. PETRI NET MARKING
// =================================================

static void print_marking(void)
{
    ESP_LOGI(TAG,
        "PETRI MARKING: P0=%d P1=%d P2=%d "
        "P3=%d P4=%d P5=%lu",

        car_available ? 1 : 0,

        (pending_requests & 0x01) ? 1 : 0,
        (pending_requests & 0x02) ? 1 : 0,
        (pending_requests & 0x04) ? 1 : 0,

        car_available ? 0 : 1,

        (unsigned long)served_count
    );
}

// =================================================
// 9. GPIO INTERRUPT
// =================================================

static void IRAM_ATTR button_isr(void *arg)
{
    uint32_t pin = (uint32_t)(uintptr_t)arg;

    BaseType_t higher_priority_task_woken = pdFALSE;

    xQueueSendFromISR(
        button_queue,
        &pin,
        &higher_priority_task_woken
    );

    if (higher_priority_task_woken)
    {
        portYIELD_FROM_ISR();
    }
}

// =================================================
// 10. IDENTIFY REQUESTED FLOOR
// =================================================

static int identify_floor(uint32_t pin)
{
    switch (pin)
    {
        case BUTTON_1: return 1;
        case BUTTON_2: return 2;
        case BUTTON_3: return 3;

        default: return 0;
    }
}

// =================================================
// 11. TASK 1: BUTTON INPUT
// =================================================

static void button_task(void *pvParameters)
{
    uint32_t pin;

    int64_t last_press[3] = {0, 0, 0};

    while (1)
    {
        if (xQueueReceive(
            button_queue,
            &pin,
            portMAX_DELAY) == pdTRUE)
        {
            // Debounce
            vTaskDelay(pdMS_TO_TICKS(40));

            if (gpio_get_level(pin) != 0)
                continue;

            int floor = identify_floor(pin);

            if (floor == 0)
                continue;

            int64_t now = esp_timer_get_time();

            if (now - last_press[floor - 1] < 250000)
                continue;

            last_press[floor - 1] = now;

            ESP_LOGI(TAG,
                "BUTTON EVENT: Floor %d", floor);

            if (xQueueSend(
                request_queue,
                &floor,
                pdMS_TO_TICKS(100)) != pdTRUE)
            {
                ESP_LOGW(TAG, "Request queue full!");
            }

            // Wait for button release
            while (gpio_get_level(pin) == 0)
            {
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }
    }
}

// =================================================
// 12. PETRI T0: ACCEPT REQUEST
// =================================================

static void collect_requests(void)
{
    int floor;

    while (xQueueReceive(
        request_queue,
        &floor,
        0) == pdTRUE)
    {
        if (floor < 1 || floor > 3)
            continue;

        uint8_t bit = (1U << (floor - 1));

        if (pending_requests & bit)
        {
            ESP_LOGI(TAG,
                "Duplicate Floor %d request ignored",
                floor);
        }
        else
        {
            pending_requests |= bit;

            ESP_LOGI(TAG,
                "PETRI T0: Token added to P%d",
                floor);

            print_marking();
        }
    }
}

// =================================================
// 13. FIND NEXT DESTINATION
// =================================================

static int find_destination(void)
{
    int destination = 0;
    int shortest_distance = 100;

    for (int floor = 1; floor <= 3; floor++)
    {
        uint8_t bit = (1U << (floor - 1));

        if (pending_requests & bit)
        {
            int distance = abs(floor - current_floor);

            if (distance < shortest_distance)
            {
                shortest_distance = distance;
                destination = floor;
            }
        }
    }

    return destination;
}

// =================================================
// 14. PETRI T1: ACQUIRE ELEVATOR
// =================================================

static void acquire_elevator(void)
{
    if (car_available)
    {
        car_available = false;

        ESP_LOGI(TAG,
            "PETRI T1: P0 consumed, P4 marked");

        print_marking();
    }
}

// =================================================
// 15. PETRI T4: RELEASE ELEVATOR
// =================================================

static void release_elevator(void)
{
    car_available = true;

    ESP_LOGI(TAG,
        "PETRI T4: Elevator available token restored");

    print_marking();
}

// =================================================
// 16. SDF ACTOR A: SENSOR SAMPLING
// =================================================

static void sdf_sensor_actor(int samples[])
{
    int variations[LOAD_SAMPLE_COUNT] = {
        -2, 0, 2, 0
    };

    for (int i = 0; i < LOAD_SAMPLE_COUNT; i++)
    {
        samples[i] =
            SIMULATED_LOAD_KG + variations[i];

        ESP_LOGI(TAG,
            "SDF Actor A: Sample %d = %d kg",
            i + 1,
            samples[i]);

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_INTERVAL_MS));
    }
}

// =================================================
// 17. SDF ACTOR B: AVERAGE CALCULATION
// =================================================

static int sdf_average_actor(int samples[])
{
    int total = 0;

    for (int i = 0; i < LOAD_SAMPLE_COUNT; i++)
    {
        total += samples[i];
    }

    int average = total / LOAD_SAMPLE_COUNT;

    ESP_LOGI(TAG,
        "SDF Actor B: Average load = %d kg",
        average);

    return average;
}

// =================================================
// 18. SDF ACTOR C: LOAD VALIDATION
// =================================================

static bool sdf_validation_actor(int average)
{
    bool overload = average > LOAD_LIMIT_KG;

    if (overload)
    {
        ESP_LOGW(TAG,
            "SDF Actor C: OVERLOAD DETECTED!");

        ESP_LOGW(TAG,
            "Average: %d kg | Limit: %d kg",
            average,
            LOAD_LIMIT_KG);
    }
    else
    {
        ESP_LOGI(TAG,
            "SDF Actor C: LOAD NORMAL");

        ESP_LOGI(TAG,
            "Average: %d kg | Limit: %d kg",
            average,
            LOAD_LIMIT_KG);
    }

    return overload;
}

// =================================================
// 19. SDF: EXECUTE ONE COMPLETE CYCLE
// =================================================

static bool sdf_run_cycle(void)
{
    int samples[LOAD_SAMPLE_COUNT];

    ESP_LOGI(TAG,
        "========== SDF CHECK START ==========");

    lcd_refresh("CHECKING LOAD");

    // Actor A: Four samples
    sdf_sensor_actor(samples);

    // Actor B: Average calculation
    average_load = sdf_average_actor(samples);

    char load_line[17];
    snprintf(load_line, sizeof(load_line), "LOAD: %d KG", average_load);
    lcd_refresh(load_line);

    // Actor C: Load validation
    overload_detected =
        sdf_validation_actor(average_load);

    if (overload_detected)
        lcd_refresh("OVERLOAD!");
    else
        lcd_refresh("LOAD NORMAL");

    ESP_LOGI(TAG,
        "SDF RESULT: Average = %d kg | Overload = %s",
        average_load,
        overload_detected ? "YES" : "NO");

    ESP_LOGI(TAG,
        "========== SDF CHECK COMPLETE ==========");

    return !overload_detected;
}

// =================================================
// 20. DOOR CYCLE WITH SDF VALIDATION
// =================================================

static void door_cycle(void)
{
    change_state(DOOR_OPENING);

    ESP_LOGI(TAG, "Door opening...");

    vTaskDelay(pdMS_TO_TICKS(700));

    change_state(DOOR_OPEN);

    ESP_LOGI(TAG,
        "Door open - waiting 5 seconds");

    vTaskDelay(pdMS_TO_TICKS(5000));

    // SDF must approve every closing attempt
    while (1)
    {
        ESP_LOGI(TAG,
            "Checking passenger load before closing");

        if (sdf_run_cycle())
        {
            ESP_LOGI(TAG,
                "LOAD NORMAL - Door closing permitted");

            break;
        }

        ESP_LOGW(TAG,
            "OVERLOAD - Door must remain OPEN!");

        ESP_LOGW(TAG,
            "Remove excess load. Retrying in 2 seconds.");

        lcd_refresh("OVERLOAD!");

        vTaskDelay(pdMS_TO_TICKS(OVERLOAD_RETRY_MS));
    }

    change_state(DOOR_CLOSING);

    ESP_LOGI(TAG, "Door closing...");

    vTaskDelay(pdMS_TO_TICKS(700));

    ESP_LOGI(TAG, "Door successfully closed");
}

// =================================================
// 21. SERVE FLOOR REQUEST
// =================================================

static void serve_floor_request(int floor)
{
    uint8_t bit = (1U << (floor - 1));

    if (pending_requests & bit)
    {
        // Consume pending request token
        pending_requests &= ~bit;

        ESP_LOGI(TAG,
            "PETRI T2: Floor %d request token consumed",
            floor);

        // Record completed service
        served_count++;

        ESP_LOGI(TAG,
            "PETRI T3: Floor %d service completed",
            floor);

        ESP_LOGI(TAG,
            "PETRI P5: Served count = %lu",
            (unsigned long)served_count);

        print_marking();
    }

    // Door opening, SDF validation and closing
    door_cycle();
}

// =================================================
// 22. TASK 2: ELEVATOR CONTROLLER
// =================================================

static void elevator_task(void *pvParameters)
{
    int first_request;

    update_floor_leds();

    ESP_LOGI(TAG,
        "Elevator initialized at Floor 1");

    print_marking();

    while (1)
    {
        // Wait for first request
        if (pending_requests == 0)
        {
            if (xQueueReceive(
                request_queue,
                &first_request,
                portMAX_DELAY) == pdTRUE)
            {
                if (first_request >= 1 &&
                    first_request <= 3)
                {
                    pending_requests |=
                        (1U << (first_request - 1));

                    ESP_LOGI(TAG,
                        "PETRI T0: Initial request accepted");
                }
            }
        }

        collect_requests();

        if (pending_requests == 0 || !car_available)
            continue;

        // Process pending requests
        while (pending_requests != 0)
        {
            collect_requests();

            int destination = find_destination();

            if (destination == 0)
                break;

            destination_floor = destination;

            ESP_LOGI(TAG,
                "Current floor: %d | Destination: %d",
                current_floor,
                destination);

            lcd_refresh(NULL);

            acquire_elevator();

            // Request at current floor
            if (destination == current_floor)
            {
                serve_floor_request(destination);

                release_elevator();

                collect_requests();

                destination_floor = 0;
                change_state(IDLE);

                continue;
            }

            int direction =
                destination > current_floor ? 1 : -1;

            if (direction > 0)
                change_state(MOVING_UP);
            else
                change_state(MOVING_DOWN);

            ESP_LOGI(TAG,
                "Moving from Floor %d to Floor %d",
                current_floor,
                destination);

            // Simulated movement
            while (current_floor != destination)
            {
                vTaskDelay(pdMS_TO_TICKS(1500));

                current_floor += direction;

                update_floor_leds();

                ESP_LOGI(TAG,
                    "Elevator reached Floor %d",
                    current_floor);

                // Accept requests during movement
                collect_requests();

                uint8_t current_bit =
                    (1U << (current_floor - 1));

                bool requested_stop =
                    (pending_requests & current_bit) != 0;

                // Stop at destination or requested floor
                if (current_floor == destination ||
                    requested_stop)
                {
                    serve_floor_request(current_floor);

                    // Continue in original direction
                    if (current_floor != destination)
                    {
                        if (direction > 0)
                            change_state(MOVING_UP);
                        else
                            change_state(MOVING_DOWN);
                    }
                }
            }

            release_elevator();

            collect_requests();

            destination_floor = 0;
            change_state(IDLE);
        }

        change_state(IDLE);

        ESP_LOGI(TAG,
            "Elevator waiting for requests");
    }
}

// =================================================
// 23. MAIN APPLICATION
// =================================================

void app_main(void)
{
    ESP_LOGI(TAG,
        "======================================");

    ESP_LOGI(TAG,
        "THREE FLOOR ELEVATOR SYSTEM");

    ESP_LOGI(TAG,
        "ESP32 + FREERTOS + FSM + PETRI + SDF");

    ESP_LOGI(TAG,
        "======================================");

    // Create queues
    button_queue = xQueueCreate(
        10,
        sizeof(uint32_t)
    );

    request_queue = xQueueCreate(
        10,
        sizeof(int)
    );

    if (button_queue == NULL ||
        request_queue == NULL)
    {
        ESP_LOGE(TAG,
            "Queue creation failed!");

        return;
    }

    // Configure LCD GPIO outputs
    gpio_config_t lcd_config = {
        .pin_bit_mask =
            (1ULL << LCD_RS) |
            (1ULL << LCD_E)  |
            (1ULL << LCD_D4) |
            (1ULL << LCD_D5) |
            (1ULL << LCD_D6) |
            (1ULL << LCD_D7),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&lcd_config));

    // Initialize LCD before starting elevator tasks
    lcd_init();
    lcd_ready = true;
    lcd_refresh("SYSTEM READY");

    // Configure buttons
    gpio_config_t button_config = {
        .pin_bit_mask =
            (1ULL << BUTTON_1) |
            (1ULL << BUTTON_2) |
            (1ULL << BUTTON_3),

        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE
    };

    ESP_ERROR_CHECK(gpio_config(&button_config));

    // Configure LEDs
    gpio_config_t led_config = {
        .pin_bit_mask =
            (1ULL << LED_1) |
            (1ULL << LED_2) |
            (1ULL << LED_3),

        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&led_config));

    update_floor_leds();

    // Install GPIO interrupt service
    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    // Register button interrupts
    ESP_ERROR_CHECK(gpio_isr_handler_add(
        BUTTON_1,
        button_isr,
        (void *)(uintptr_t)BUTTON_1
    ));

    ESP_ERROR_CHECK(gpio_isr_handler_add(
        BUTTON_2,
        button_isr,
        (void *)(uintptr_t)BUTTON_2
    ));

    ESP_ERROR_CHECK(gpio_isr_handler_add(
        BUTTON_3,
        button_isr,
        (void *)(uintptr_t)BUTTON_3
    ));

    // Task 1: Button input
    BaseType_t button_result = xTaskCreate(
        button_task,
        "button_task",
        3072,
        NULL,
        5,
        NULL
    );

    // Task 2: Elevator FSM + Petri Net
    BaseType_t elevator_result = xTaskCreate(
        elevator_task,
        "elevator_task",
        4096,
        NULL,
        4,
        NULL
    );

    // No separate SDF task.
    // SDF executes inside door_cycle() before every closing attempt.

    if (button_result != pdPASS ||
        elevator_result != pdPASS)
    {
        ESP_LOGE(TAG,
            "FreeRTOS task creation failed!");

        return;
    }

    ESP_LOGI(TAG, "Button task initialized");
    ESP_LOGI(TAG, "LCD 1602A initialized");
    ESP_LOGI(TAG, "Elevator FSM initialized");
    ESP_LOGI(TAG, "Petri Net initialized");
    ESP_LOGI(TAG, "SDF door interlock initialized");

    ESP_LOGI(TAG, "Three-floor elevator ready!");
}
