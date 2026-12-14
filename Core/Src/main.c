/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body (ROBOT TU CAN BANG STM32F407VET6)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mpu6050.h"
#include "balance.h"
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
uint8_t uart_rx_byte = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
int main(void)
{
  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_TIM6_Init();
  MX_TIM8_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  // Cấu hình LED Heartbeat trên STM32 (PA1, PA6, PA7, PC13)
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIO_InitTypeDef led_init = {0};
  led_init.Mode = GPIO_MODE_OUTPUT_PP;
  led_init.Pull = GPIO_NOPULL;
  led_init.Speed = GPIO_SPEED_FREQ_LOW;
  led_init.Pin = GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_7;
  HAL_GPIO_Init(GPIOA, &led_init);
  led_init.Pin = GPIO_PIN_13;
  HAL_GPIO_Init(GPIOC, &led_init);

  // 1. Khởi tạo thuật toán cân bằng & dừng động cơ
  Balance_Init();

  // 2. Bật PWM động cơ (TIM1_CH1: PE9, TIM1_CH2: PE11 - Tần số 1 kHz)
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

  // 3. Bật chế độ đếm Encoder phần cứng (TIM8: Bánh trái, TIM4: Bánh phải)
  HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

  // 4. Bật nhận ngắt 1 byte UART2 từ ESP32-C6 (bật sớm để không lỡ lệnh)
  HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);

  // 5. Khởi tạo MPU6050 qua I2C1 (PB6/PB7) với cơ chế tự thử lại 10 lần
  HAL_Delay(100);
  uint8_t mpu_status = 1;
  for (int retry = 0; retry < 10; retry++) {
    if (MPU6050_Init(&hi2c1) == 0) {
      mpu_status = 0; // Thành công
      break;
    }
    HAL_Delay(50);
  }

  if (mpu_status == 0) {
    // Lấy mẫu calib gyro (để xe đứng yên trong khoảng 1 giây)
    MPU6050_Calibrate(300);
  }

  // 6. Bật Timer 6 ngắt chu kỳ 5ms (vòng lặp cân bằng và PID bắt đầu chạy)
  HAL_TIM_Base_Start_IT(&htim6);
  /* USER CODE END 2 */

  /* Infinite loop */
  uint8_t loop_count = 0;
  while (1)
  {
    // Tự kích hoạt lại ngắt nhận UART2 nếu chẳng may HAL ngắt RX sau lỗi nhiễu/ORE
    if (huart2.RxState == HAL_UART_STATE_READY) {
      __HAL_UART_CLEAR_OREFLAG(&huart2);
      HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);
    }

    // Gửi dữ liệu góc, tốc độ, PWM và trạng thái lên ESP32-C6 mỗi 50ms
    Balance_SendTelemetry();

    // Nhấp nháy đèn LED Heartbeat mỗi 250ms (5 nhịp x 50ms)
    if (++loop_count >= 5) {
      loop_count = 0;
      HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_7);
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    }

    HAL_Delay(50);
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6) {
    Balance_Loop_5ms();
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2) {
    Balance_ProcessUartChar(uart_rx_byte);
    HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2) {
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);
  }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}
