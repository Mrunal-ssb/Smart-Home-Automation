/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stm32f405xx.h"
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "lcd.h"
#include <stdbool.h>
#include <stdio.h>
#include "m95640_driver.h"
#include <string.h>
#include "semphr.h"
#include "stm32f405xx.h"
#include <stdint.h>
#include "queue.h"
#include "receiver.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* ===== Motor Control Pins ===== */
#define MOTOR_INPUT1_PIN    9   // PA9
#define MOTOR_INPUT2_PIN    10  // PA10

extern UART_HandleTypeDef huart2;

/* ===== Sensor Pins ===== */
#define VIBRATION_SENSOR_PORT   GPIOB
#define VIBRATION_SENSOR_PIN    GPIO_PIN_5    // SW420 DO -> PB5

#define IR_COLLISION_SENSOR_PORT    GPIOC
#define IR_COLLISION_SENSOR_PIN     13U           // IR DO -> PC13

/* ===== System Thresholds ===== */
#define TEMPERATURE_THRESHOLD_CELSIUS  30

/* ===== Global System State Flags ===== */
volatile bool g_is_engine_shutdown_required = false;
volatile bool g_is_shutdown_due_to_overheating = false;
volatile bool g_is_shutdown_due_to_vibration = false;
volatile bool g_is_shutdown_due_to_collision = false;

/* ===== EEPROM Configuration ===== */
#define EEPROM_BASE_ADDRESS    0X0000
#define MAX_USERS              5
#define USER_SLOT_SIZE_BYTES   8      // Bytes reserved per user
#define USER_CODE_LENGTH       4
#define GET_USER_SLOT_ADDRESS(user_index)   (EEPROM_BASE_ADDRESS + ((user_index) * USER_SLOT_SIZE_BYTES))

/* ===== LED Control Macros ===== */
#define LED_GREEN_ON()   (GPIOC->ODR |=  (1U<<8))
#define LED_GREEN_OFF()  (GPIOC->ODR &= ~(1U<<8))
#define LED_RED_ON()     (GPIOC->ODR |=  (1U<<12))
#define LED_RED_OFF()    (GPIOC->ODR &= ~(1U<<12))

/* ===== IR Remote Button Addresses ===== */
#define IR_CODE_POWER   0x01FE48B7u
#define IR_CODE_STAR    0x01FE58A7u
#define IR_CODE_HASH    0x01FE7887u
#define IR_CODE_0       0x01FEE01Fu
#define IR_CODE_1       0x01FE50AFu
#define IR_CODE_2       0x01FED827u
#define IR_CODE_3       0x01FEF807u
#define IR_CODE_4       0x01FE30CFu
#define IR_CODE_5       0x01FEB04Fu
#define IR_CODE_6       0x01FE708Fu
#define IR_CODE_7       0x01FE00FFu
#define IR_CODE_8       0x01FEF00Fu
#define IR_CODE_9       0x01FE9867u
#define IR_CODE_A       0x01FE807Fu
#define IR_CODE_B       0x01FE40BFu
#define IR_CODE_C       0x01FEC03Fu
#define IR_CODE_D       0x01FE20DFu

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

// --- Motor Control Functions ---
void motor_move_forward(void) {
    GPIOA->ODR |= (1 << MOTOR_INPUT1_PIN);
    GPIOA->ODR &= ~(1 << MOTOR_INPUT2_PIN);
}
void motor_stop(void) {
    GPIOA->ODR &= ~(1 << MOTOR_INPUT1_PIN);
    GPIOA->ODR &= ~(1 << MOTOR_INPUT2_PIN);
}
void motor_gpio_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    // Set PA9 and PA10 as output
    GPIOA->MODER |= (1 << (MOTOR_INPUT1_PIN * 2)) | (1 << (MOTOR_INPUT2_PIN * 2));
    // Set output type as push-pull
    GPIOA->OTYPER &= ~((1 << MOTOR_INPUT1_PIN) | (1 << MOTOR_INPUT2_PIN));
    // Set speed to very high
    GPIOA->OSPEEDR |= (3 << (MOTOR_INPUT1_PIN * 2)) | (3 << (MOTOR_INPUT2_PIN * 2));
}

// --- ADC for Temperature Sensor (PC2 = ADC1_IN12) ---
volatile int g_current_temperature_c = 0;
uint16_t g_adc_raw_value;
float g_adc_voltage, g_temp_intermediate;

void temperature_adc_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    GPIOC->MODER |= (3 << (2 * 2));   // Configure PC2 for analog mode

    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    ADC1->SQR3 = 12; // Select channel 12 for conversion
    ADC1->CR1 = 0;
    ADC1->CR2 |= ADC_CR2_CONT | ADC_CR2_ADON; // Continuous conversion, ADC enabled
}
uint16_t temperature_adc_read(void) {
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while (!(ADC1->SR & ADC_SR_EOC));
    return ADC1->DR;
}

// --- Function Prototypes for RTOS Tasks ---
void access_control_ui_task(void *params);
static char ir_remote_get_key_non_blocking(void);
static char ui_wait_for_keypress(void);

/* ===================== EEPROM Helper Functions ====================== */
static void eeprom_read_user_code(uint8_t user_index, char output_code_buffer[USER_CODE_LENGTH+1])
{
    uint32_t eeprom_address = GET_USER_SLOT_ADDRESS(user_index);
    uint8_t read_buffer[USER_CODE_LENGTH];
    EepromReadBuffer_HAL(eeprom_address, read_buffer, USER_CODE_LENGTH);
    for (int i=0; i < USER_CODE_LENGTH; i++) output_code_buffer[i] = (char)read_buffer[i];
    output_code_buffer[USER_CODE_LENGTH] = '\0';
}

static void eeprom_write_user_code(uint8_t user_index, const char code_to_write[USER_CODE_LENGTH])
{
    uint32_t eeprom_address = GET_USER_SLOT_ADDRESS(user_index);
    EepromWriteBuffer_HAL(eeprom_address, (uint8_t*)code_to_write, USER_CODE_LENGTH);
}

/* If a user slot is blank (all 0xFF), it is initialized with a default code "1234". */
static void eeprom_initialize_default_codes(void)
{
    for (uint8_t user_index = 0; user_index < MAX_USERS; user_index++)
    {
        uint8_t raw_eeprom_data[USER_CODE_LENGTH];
        EepromReadBuffer_HAL(GET_USER_SLOT_ADDRESS(user_index), raw_eeprom_data, USER_CODE_LENGTH);
        bool is_slot_blank = true;
        for (int i=0; i < USER_CODE_LENGTH; i++) {
            if (raw_eeprom_data[i] != 0xFF) {
                is_slot_blank = false;
                break;
            }
        }
        if (is_slot_blank) {
            const char default_code[USER_CODE_LENGTH] = {'1','2','3','4'};
            EepromWriteBuffer_HAL(GET_USER_SLOT_ADDRESS(user_index), (uint8_t*)default_code, USER_CODE_LENGTH);
            vTaskDelay(pdMS_TO_TICKS(5)); // Brief delay for EEPROM write cycle
        }
    }
}

/* ===================== LCD Helper Functions ====================== */
static void lcd_clear_screen(void)
{
    lprint(0x80, "                "); // Clear top row
    lprint(0xC0, "                "); // Clear bottom row
}

static void lcd_display_on_top_row(const char* text)
{
    char line_buffer[17] = "                ";
    strncpy(line_buffer, text, 16);
    lprint(0x80, line_buffer);
}

static void lcd_display_on_bottom_row(const char* text)
{
    char line_buffer[17] = "                ";
    strncpy(line_buffer, text, 16);
    lprint(0xC0, line_buffer);
}

/* ===================== IR Remote and UI Input Functions ====================== */
/**
 * @brief Polls the IR receiver and translates known codes to characters.
 * @return Character corresponding to the pressed key, or 0 if no key is pressed.
 */
static char ir_remote_get_key_non_blocking(void)
{
    uint32_t received_code;
    if (HX1838_GetCode(&received_code, 200) == pdPASS) {
        switch (received_code) {
            case IR_CODE_POWER: return 'P';
            case IR_CODE_0:     return '0';
            case IR_CODE_1:     return '1';
            case IR_CODE_2:     return '2';
            case IR_CODE_3:     return '3';
            case IR_CODE_4:     return '4';
            case IR_CODE_5:     return '5';
            case IR_CODE_6:     return '6';
            case IR_CODE_7:     return '7';
            case IR_CODE_8:     return '8';
            case IR_CODE_9:     return '9';
            case IR_CODE_STAR:  return '*';
            case IR_CODE_HASH:  return '#';
            case IR_CODE_A:     return 'A';
            case IR_CODE_B:     return 'B';
            case IR_CODE_C:     return 'C';
            case IR_CODE_D:     return 'D';
            default:        return 0; // Unknown code
        }
    }
    return 0; // No code received
}

/**
 * @brief Waits indefinitely until a key is pressed on the IR remote.
 * @return Character corresponding to the pressed key.
 */
static char ui_wait_for_keypress(void)
{
    char pressed_key;
    do {
        pressed_key = ir_remote_get_key_non_blocking();
        vTaskDelay(pdMS_TO_TICKS(20));
    } while (pressed_key == 0);
    return pressed_key;
}

/**
 * @brief Guides the user to select a User ID from 1 to 5.
 * @return The selected user index (0-4), or 0xFF if cancelled with '*'.
 */
static uint8_t ui_prompt_for_user_id(void)
{
    lcd_clear_screen();
    lcd_display_on_top_row("EnterUserID 1-5:");
    lcd_display_on_bottom_row("Then press #");

    char user_id_char = 0;
    while (1)
    {
        char pressed_key = ui_wait_for_keypress();
        if (pressed_key >= '1' && pressed_key <= '5') {
            user_id_char = pressed_key;
            char display_message[17] = "Selected: X     ";
            display_message[10] = user_id_char;
            lcd_display_on_bottom_row(display_message);
        } else if (pressed_key == '#') {
            if (user_id_char >= '1' && user_id_char <= '5') {
                return (uint8_t)(user_id_char - '1'); // Convert '1'-'5' to 0-4
            }
        } else if (pressed_key == '*') {
            return 0xFF; // Cancel operation
        }
    }
}

/**
 * @brief Prompts the user to enter a 4-digit security code.
 * @param code_buffer Array to store the entered code.
 * @return true if a 4-digit code was entered and confirmed with '#', false if cancelled with '*'.
 */
static bool ui_prompt_for_security_code(char code_buffer[USER_CODE_LENGTH])
{
    lcd_clear_screen();
    lcd_display_on_top_row("Security Code:");
    char display_buffer[17] = "Code:            ";
    uint8_t code_digit_index = 0;

    while (1)
    {
        char pressed_key = ui_wait_for_keypress();
        if (pressed_key >= '0' && pressed_key <= '9') {
            if (code_digit_index < USER_CODE_LENGTH) {
                code_buffer[code_digit_index++] = pressed_key;
                int cursor_position = 6 + code_digit_index - 1;
                if (cursor_position >= 0 && cursor_position < 16) display_buffer[cursor_position] = '*';
                lcd_display_on_bottom_row(display_buffer);
            }
        } else if (pressed_key == '#') {
            if (code_digit_index == USER_CODE_LENGTH) return true; // Confirm
        } else if (pressed_key == '*') {
            return false; // Cancel
        }
    }
}
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// --- RTOS Tasks ---

/**
 * @brief Task to periodically read the temperature sensor and set a global flag on overheating.
 */
void temperature_monitor_task(void *argument) {
    for (;;) {
        g_adc_raw_value = temperature_adc_read();
        g_adc_voltage = (g_adc_raw_value / 4095.0) * 3.3;
        g_temp_intermediate = -50.0 * g_adc_voltage;
        g_current_temperature_c = (int)(g_temp_intermediate + 107.5);

        if (g_current_temperature_c > TEMPERATURE_THRESHOLD_CELSIUS) {
            g_is_shutdown_due_to_overheating = true;
        } else {
            g_is_shutdown_due_to_overheating = false;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/**
 * @brief Task to monitor the vibration sensor and set a flag upon detecting vibration.
 */
void vibration_sensor_task(void *argument) {
    uint8_t previous_state = HAL_GPIO_ReadPin(VIBRATION_SENSOR_PORT, VIBRATION_SENSOR_PIN);
    for (;;) {
        uint8_t current_state = HAL_GPIO_ReadPin(VIBRATION_SENSOR_PORT, VIBRATION_SENSOR_PIN);
        if (current_state != previous_state) {
            vTaskDelay(pdMS_TO_TICKS(30)); // Debounce delay
            current_state = HAL_GPIO_ReadPin(VIBRATION_SENSOR_PORT, VIBRATION_SENSOR_PIN);
            if (current_state != previous_state) {
                previous_state = current_state;
                if (current_state == GPIO_PIN_SET) {
                    g_is_shutdown_due_to_vibration = true;
                    vTaskDelay(pdMS_TO_TICKS(10000));   // Latching delay to keep flag active
                } else {
                    g_is_shutdown_due_to_vibration = false;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/**
 * @brief Task to monitor the IR collision sensor and set a flag if an obstacle is detected.
 */
void collision_detector_task(void *argument) {
    bool last_sensor_reading = 0;
    uint32_t stable_reading_duration_ms = 0;
    for (;;) {
        // Read sensor pin, invert logic (0V = obstacle detected)
        uint8_t current_sensor_reading = ((IR_COLLISION_SENSOR_PORT->IDR >> IR_COLLISION_SENSOR_PIN) & 0x1U) ? 0U : 1U;
        if (current_sensor_reading != last_sensor_reading) {
            last_sensor_reading = current_sensor_reading;
            stable_reading_duration_ms = 0;
        } else {
            if (stable_reading_duration_ms < 1000) stable_reading_duration_ms++;
        }

        // Update global flag only after the reading has been stable for 30ms to debounce
        if (stable_reading_duration_ms == 30) {
        	if (current_sensor_reading) {
        	    g_is_shutdown_due_to_collision = true;
            } else {
        	    g_is_shutdown_due_to_collision = false;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

/**
 * @brief Helper function to transmit an alert message via UART.
 */
void uart_send_alert(const char *message) {
    HAL_UART_Transmit(&huart2, (uint8_t *)message, strlen(message), HAL_MAX_DELAY);
    HAL_UART_Transmit(&huart2, (uint8_t *)"\r\n", 2, HAL_MAX_DELAY); // Send newline
}

/**
 * @brief Main engine control task. Stops the motor and sends alerts if any hazard is detected.
 */
void engine_control_and_alert_task(void *argument) {
    LcdInit();
    LcdFxn(0, 0x01); // Clear LCD screen
    lprint(0x80, "System Ready");
    for (;;) {
        g_is_engine_shutdown_required = g_is_shutdown_due_to_overheating || g_is_shutdown_due_to_vibration || g_is_shutdown_due_to_collision;

        if (g_is_engine_shutdown_required) {
            motor_stop();
            if (g_is_shutdown_due_to_overheating) {
                lcd_display_on_bottom_row("Over Temp!      ");
                uart_send_alert("ALERT: Over Temp!");
            }
            else if (g_is_shutdown_due_to_vibration) {
                lcd_display_on_bottom_row("Vibration!      ");
                uart_send_alert("ALERT: Vibration detected!");
            }
            else if (g_is_shutdown_due_to_collision) {
                lcd_display_on_bottom_row("Collision!      ");
                uart_send_alert("ALERT: Collision detected!");
            }
        } else {
            motor_move_forward();
            lcd_display_on_bottom_row("Engine ON       ");
            // Note: Sending frequent "Engine ON" messages might be too verbose.
            // Consider sending it only on state change.
        }
        vTaskDelay(pdMS_TO_TICKS(500)); // Check status more frequently
    }
}

/**
 * @brief Task for handling user authentication and interaction via IR remote and LCD.
 */
void access_control_ui_task(void *params)
{
    eeprom_initialize_default_codes();
    lcd_clear_screen();
    lcd_display_on_top_row("Press Power");
    LED_GREEN_OFF();
    LED_RED_OFF();

    // Wait for the Power button to be pressed
    while (1) {
        if (ir_remote_get_key_non_blocking() == 'P') break;
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    // Display welcome message
    lcd_clear_screen();
    lcd_display_on_top_row("Welcome");
    lcd_display_on_bottom_row("Press * to start");
    while (1) {
        if (ir_remote_get_key_non_blocking() == '*') break;
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    // Main authentication loop
    while (1)
    {
        LED_GREEN_OFF();
        LED_RED_OFF();

        // --- User ID Step ---
        uint8_t selected_user_index;
        while (1) {
            selected_user_index = ui_prompt_for_user_id();
            if (selected_user_index < MAX_USERS) break; // Valid user index 0-4
        }

        // --- Security Code Step ---
        char entered_code[USER_CODE_LENGTH];
        if (!ui_prompt_for_security_code(entered_code)) {
            continue; // User cancelled, restart loop
        }

        // --- Verification Step ---
        char stored_code[USER_CODE_LENGTH+1];
        eeprom_read_user_code(selected_user_index, stored_code);

        if (strncmp(entered_code, stored_code, USER_CODE_LENGTH) == 0) {
            lcd_clear_screen();
            lcd_display_on_top_row("Access Granted");
            LED_GREEN_ON();
            vTaskDelay(pdMS_TO_TICKS(800));
            LED_GREEN_OFF();

            // --- Post-Authentication Menu ---
            while (1) {
                lcd_clear_screen();
                lcd_display_on_top_row("Menu:");
                lcd_display_on_bottom_row("A=ChgPwd B=Enter");
                char menu_choice = ui_wait_for_keypress();

                if (menu_choice == 'A') { // Change Password
                    lcd_clear_screen();
                    lcd_display_on_top_row("New Security Code:");
                    char new_security_code[USER_CODE_LENGTH];
                    if (ui_prompt_for_security_code(new_security_code)) {
                        eeprom_write_user_code(selected_user_index, new_security_code);
                        vTaskDelay(pdMS_TO_TICKS(10)); // EEPROM write delay
                        lcd_clear_screen();
                        lcd_display_on_top_row("Password Changed!");
                        vTaskDelay(pdMS_TO_TICKS(1200));
                    }
                    break; // Return to user selection
                }
                else if (menu_choice == 'B') { // Enter System
                    lcd_clear_screen();
                    lcd_display_on_top_row("Entering System...");
                    vTaskDelay(pdMS_TO_TICKS(1200));
                    // Start all the monitoring and control tasks
                    xTaskCreate(temperature_monitor_task, "TempMon", 256, NULL, 1, NULL);
				    xTaskCreate(vibration_sensor_task, "VibeMon", 256, NULL, 1, NULL);
                    xTaskCreate(collision_detector_task, "CollideMon", 256, NULL, 1, NULL);
				    xTaskCreate(engine_control_and_alert_task, "EngineCtrl", 256, NULL, 1, NULL);
				    vTaskDelete(NULL); // Delete this UI task
                }
            }
        } else { // Access Denied
            lcd_clear_screen();
            lcd_display_on_top_row("Access Denied.");
            lcd_display_on_bottom_row("Try Again!");
            LED_RED_ON();
            vTaskDelay(pdMS_TO_TICKS(1200));
            LED_RED_OFF();
        }
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_SPI1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  SpiEepromInit_HAL();
  temperature_adc_init();
  LcdInit();
  motor_gpio_init();
  HX1838_Init(&htim2, GPIO_PIN_5); // Initialize IR receiver

  // Create the initial task for user interface and access control
  xTaskCreate(access_control_ui_task, "AccessUI", 256, NULL, 2, NULL);

  // Start the RTOS scheduler
  vTaskStartScheduler();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM3 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM3) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  * where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
