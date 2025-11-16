#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/i2c_master.h"
#include "esp_console.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "linenoise/linenoise.h"
#include <ssd1306.h>


// === KONFIGURACJA PINÓW ===
#define BUTTON_GPIO      GPIO_NUM_4
#define SERVO_GPIO       GPIO_NUM_18

// I2C dla SSD1306
#define I2C_MASTER_SCL   GPIO_NUM_25
#define I2C_MASTER_SDA   GPIO_NUM_26
#define I2C_MASTER_FREQ  400000

// LEDC dla serwa
#define LEDC_TIMER       LEDC_TIMER_0
#define LEDC_MODE        LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL     LEDC_CHANNEL_0
#define LEDC_FREQUENCY   50
#define LEDC_RESOLUTION  LEDC_TIMER_13_BIT

// Wartości PWM dla serwa (13-bit: 0-8191)
#define SERVO_MIN_DUTY   410   // ~1ms (0°)
#define SERVO_MAX_DUTY   820   // ~2ms (90°)

static const char *TAG = "DOORS";

// === GLOBALNE ZMIENNE ===
typedef enum {
    DOOR_CLOSED = 0,
    DOOR_OPEN = 1
} door_state_t;

typedef struct {
    door_state_t state;
    bool blocked;
} door_system_t;

static door_system_t door_system = {
    .state = DOOR_CLOSED,
    .blocked = true
};

static ssd1306_handle_t display = NULL;
static QueueHandle_t button_evt_queue = NULL;

// === DEKLARACJE FUNKCJI ===
static void IRAM_ATTR button_isr_handler(void* arg);
static void button_task(void* arg);
static void init_i2c_lcd(void);
static void init_servo(void);
static void init_button(void);
static void init_console(void);
static void set_servo_angle(uint8_t angle);
static void update_display(void);
static void show_temp_message(const char* line1, const char* line2);
static int cmd_open(int argc, char **argv);
static int cmd_close(int argc, char **argv);

// === INICJALIZACJA I2C + LCD ===
static void init_i2c_lcd(void) {
    ESP_LOGI(TAG, "Initializing I2C and SSD1306...");
    
    // 1. Konfiguracja I2C bus
    i2c_master_bus_config_t i2c_bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = I2C_MASTER_SCL,
        .sda_io_num = I2C_MASTER_SDA,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    
    i2c_master_bus_handle_t i2c_bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &i2c_bus_handle));
    
    // 2. Konfiguracja SSD1306
    ssd1306_config_t cfg = {
        .width  = 128,
        .height = 64,
        .fb     = NULL, // let driver allocate internally
        .fb_len = 0,
        .iface.i2c = {
            .port     = I2C_NUM_0,
            .addr     = 0x3C,        // typical SSD1306 I2C address
            .rst_gpio = GPIO_NUM_NC, // no reset pin
        },
    };

    ESP_ERROR_CHECK(ssd1306_new_i2c(&cfg, &display));
    ESP_ERROR_CHECK(ssd1306_clear(display));
    
    ESP_LOGI(TAG, "SSD1306 initialized successfully");
}

// === INICJALIZACJA SERWA ===
static void init_servo(void) {
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_MODE,
        .duty_resolution = LEDC_RESOLUTION,
        .timer_num = LEDC_TIMER,
        .freq_hz = LEDC_FREQUENCY,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));
    
    ledc_channel_config_t ledc_channel = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = LEDC_MODE,
        .channel = LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER,
        .duty = 0,
        .hpoint = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
    
    set_servo_angle(0);
    ESP_LOGI(TAG, "Servo initialized");
}

// === USTAWIENIE KĄTA SERWA ===
static void set_servo_angle(uint8_t angle) {
    if (angle > 90) angle = 90;
    uint32_t duty = SERVO_MIN_DUTY + (angle * (SERVO_MAX_DUTY - SERVO_MIN_DUTY) / 90);
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_MODE, LEDC_CHANNEL));
}

// === OBSŁUGA PRZERWANIA PRZYCISKU ===
static void IRAM_ATTR button_isr_handler(void* arg) {
    uint32_t gpio_num = (uint32_t) arg;
    xQueueSendFromISR(button_evt_queue, &gpio_num, NULL);
}

// === ZADANIE OBSŁUGI PRZYCISKU ===
static void button_task(void* arg) {
    uint32_t io_num;
    
    while (1) {
        if (xQueueReceive(button_evt_queue, &io_num, portMAX_DELAY)) {
            vTaskDelay(pdMS_TO_TICKS(50)); // Debouncing
            
            if (gpio_get_level(io_num) == 0) {
                door_system.blocked = !door_system.blocked;
                ESP_LOGI(TAG, "Button pressed - Door %s", 
                         door_system.blocked ? "BLOCKED" : "UNBLOCKED");
                update_display();
            }
        }
    }
}

// === INICJALIZACJA PRZYCISKU ===
static void init_button(void) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE
    };
    gpio_config(&io_conf);
    
    button_evt_queue = xQueueCreate(10, sizeof(uint32_t));
    xTaskCreate(button_task, "button_task", 2048, NULL, 10, NULL);
    
    gpio_install_isr_service(0);
    gpio_isr_handler_add(BUTTON_GPIO, button_isr_handler, (void*) BUTTON_GPIO);
    
    ESP_LOGI(TAG, "Button initialized on GPIO %d", BUTTON_GPIO);
}

// === AKTUALIZACJA WYŚWIETLACZA ===
static void update_display(void) {
    // Wyczyść ekran
    ESP_ERROR_CHECK(ssd1306_clear(display));
    
    // Wyświetl stan drzwi (duża czcionka, górna część)
    if (door_system.state == DOOR_CLOSED) {
        ESP_ERROR_CHECK(ssd1306_draw_text_scaled(display, 10, 5, "CLOSED", true, 2));
    } else {
        ESP_ERROR_CHECK(ssd1306_draw_text_scaled(display, 20, 5, "OPEN", true, 2));
    }
    
    // Linia oddzielająca
    ESP_ERROR_CHECK(ssd1306_draw_line(display, 0, 30, 127, 30, true));
    
    // Wyświetl stan blokady (dolna część)
    if (door_system.blocked) {
        ESP_ERROR_CHECK(ssd1306_draw_text_scaled(display, 5, 38, "BLOCKED", true, 2));
    } else {
        ESP_ERROR_CHECK(ssd1306_draw_text_scaled(display, 0, 38, "UNBLOCKED", true, 2));
    }
    
    // Odśwież wyświetlacz
    ESP_ERROR_CHECK(ssd1306_display(display));
}

// === WYŚWIETLENIE TYMCZASOWEGO KOMUNIKATU ===
static void show_temp_message(const char* line1, const char* line2) {
    ESP_ERROR_CHECK(ssd1306_clear(display));
    
    // Pierwsza linia (wycentrowana)
    ESP_ERROR_CHECK(ssd1306_draw_text_scaled(display, 10, 10, line1, true, 2));
    
    // Druga linia (jeśli jest)
    if (line2) {
        ESP_ERROR_CHECK(ssd1306_draw_text_scaled(display, 10, 35, line2, true, 2));
    }
    
    ESP_ERROR_CHECK(ssd1306_display(display));
    vTaskDelay(pdMS_TO_TICKS(2000));
    update_display();
}

// === KOMENDA: OPEN ===
static int cmd_open(int argc, char **argv) {
    if (door_system.blocked) {
        ESP_LOGW(TAG, "Cannot open - door is BLOCKED");
        show_temp_message("ERROR", "BLOCKED");
        return 1;
    }
    
    if (door_system.state == DOOR_OPEN) {
        ESP_LOGW(TAG, "Door already open");
        show_temp_message("ERROR", "ALREADY\nOPEN");
        return 1;
    }
    
    ESP_LOGI(TAG, "Opening door...");
    door_system.state = DOOR_OPEN;
    
    for (int angle = 0; angle <= 90; angle += 5) {
        set_servo_angle(angle);
        vTaskDelay(pdMS_TO_TICKS(30));
    }
    
    update_display();
    ESP_LOGI(TAG, "Door opened");
    return 0;
}

// === KOMENDA: CLOSE ===
static int cmd_close(int argc, char **argv) {
    if (door_system.blocked) {
        ESP_LOGW(TAG, "Cannot close - door is BLOCKED");
        show_temp_message("ERROR", "BLOCKED");
        return 1;
    }
    
    if (door_system.state == DOOR_CLOSED) {
        ESP_LOGW(TAG, "Door already closed");
        show_temp_message("ERROR", "ALREADY\nCLOSED");
        return 1;
    }
    
    ESP_LOGI(TAG, "Closing door...");
    door_system.state = DOOR_CLOSED;
    
    for (int angle = 90; angle >= 0; angle -= 5) {
        set_servo_angle(angle);
        vTaskDelay(pdMS_TO_TICKS(30));
    }
    
    update_display();
    ESP_LOGI(TAG, "Door closed");
    return 0;
}

// === INICJALIZACJA KONSOLI ===
static void init_console(void) {
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "doors> ";
    repl_config.max_cmdline_length = 256;
    
    esp_console_dev_uart_config_t uart_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart_config, &repl_config, &repl));
    
    // Rejestracja komend
    const esp_console_cmd_t cmd_open_def = {
        .command = "open",
        .help = "Open the door",
        .hint = NULL,
        .func = &cmd_open,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&cmd_open_def));
    
    const esp_console_cmd_t cmd_close_def = {
        .command = "close",
        .help = "Close the door",
        .hint = NULL,
        .func = &cmd_close,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&cmd_close_def));
    
    ESP_LOGI(TAG, "Console initialized. Commands: open, close");
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}

// === GŁÓWNA FUNKCJA ===
void app_main(void) {
    ESP_LOGI(TAG, "=== Automatic Door System ===");
    
    // Inicjalizacja NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    // Inicjalizacja peryferiów
    init_i2c_lcd();
    init_servo();
    init_button();
    
    // Wyświetl stan początkowy
    update_display();
    
    ESP_LOGI(TAG, "System ready!");
    ESP_LOGI(TAG, "Press button to toggle lock");
    ESP_LOGI(TAG, "Use 'open' or 'close' commands");
    
    // Inicjalizacja konsoli
    init_console();
}