/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "cmsis_os.h"
#include "dfsdm.h"
#include "i2c.h"
#include "quadspi.h"
#include "spi.h"
#include "usart.h"
#include "usb_otg.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "arm_math.h"
#include <math.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BLOCK_SIZE 32
#define NUM_TAPS 29
#define ENABLE_BOOT_LOG 0
#define RUN_FIR_KNOWN_SIGNAL_TEST 0
#define TEST_FS_HZ 100.0f
#define TEST_PI 3.14159265358979323846f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
#if RUN_FIR_KNOWN_SIGNAL_TEST
static float32_t firState[BLOCK_SIZE + NUM_TAPS - 1];
static float32_t testInput[BLOCK_SIZE];
static float32_t testOutput[BLOCK_SIZE];

static const float32_t firCoeffs[NUM_TAPS] = {
  0.001066400f,
  0.002126086f,
  0.003159338f,
  0.003059846f,
  0.000000000f,
  -0.007058660f,
  -0.016518593f,
  -0.023293856f,
  -0.019979518f,
  0.000000000f,
  0.038574588f,
  0.090551233f,
  0.144100964f,
  0.184467614f,
  0.199489118f,
  0.184467614f,
  0.144100964f,
  0.090551233f,
  0.038574588f,
  0.000000000f,
  -0.019979518f,
  -0.023293856f,
  -0.016518593f,
  -0.007058660f,
  0.000000000f,
  0.003059846f,
  0.003159338f,
  0.002126086f,
  0.001066400f
};
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */
#if ENABLE_BOOT_LOG
static void EarlyUartWriteString(const char *text);
#endif
#if RUN_FIR_KNOWN_SIGNAL_TEST
static void RunFirKnownSignalTest(void);
static int FormatFloat6(char *text, uint32_t textSize, float32_t value);
static void UartWriteString(const char *text);
#endif

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_DFSDM1_Init();
  MX_I2C2_Init();
  MX_QUADSPI_Init();
  MX_SPI3_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  /* USER CODE BEGIN 2 */
#if ENABLE_BOOT_LOG
  EarlyUartWriteString("boot: uart ok, starting rtos\r\n");
#endif
#if RUN_FIR_KNOWN_SIGNAL_TEST
  RunFirKnownSignalTest();
#endif

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
}

/* USER CODE BEGIN 4 */
#if ENABLE_BOOT_LOG
static void EarlyUartWriteString(const char *text)
{
  uint16_t len = 0;

  while (text[len] != '\0')
  {
    len++;
  }

  HAL_UART_Transmit(&huart1, (uint8_t *)text, len, 1000U);
}
#endif

#if RUN_FIR_KNOWN_SIGNAL_TEST
static void RunFirKnownSignalTest(void)
{
  arm_fir_instance_f32 fir;
  char line[96];

  for (uint32_t n = 0; n < BLOCK_SIZE; n++)
  {
    const float32_t t = (float32_t)n / TEST_FS_HZ;
    testInput[n] = sinf(2.0f * TEST_PI * 5.0f * t)
                 + (0.5f * sinf(2.0f * TEST_PI * 50.0f * t));
  }

  arm_fir_init_f32(&fir, NUM_TAPS, (float32_t *)firCoeffs, firState, BLOCK_SIZE);
  arm_fir_f32(&fir, testInput, testOutput, BLOCK_SIZE);

  UartWriteString("n,input,filtered\r\n");
  for (uint32_t n = 0; n < BLOCK_SIZE; n++)
  {
    int len = snprintf(line, sizeof(line), "%lu,", (unsigned long)n);
    len += FormatFloat6(&line[len], (uint32_t)(sizeof(line) - (uint32_t)len), testInput[n]);
    len += snprintf(&line[len], sizeof(line) - (uint32_t)len, ",");
    len += FormatFloat6(&line[len], (uint32_t)(sizeof(line) - (uint32_t)len), testOutput[n]);
    len += snprintf(&line[len], sizeof(line) - (uint32_t)len, "\r\n");
    if (len > 0)
    {
      HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)len, HAL_MAX_DELAY);
    }
  }
}

static int FormatFloat6(char *text, uint32_t textSize, float32_t value)
{
  int32_t scaled = (int32_t)((value * 1000000.0f) + ((value >= 0.0f) ? 0.5f : -0.5f));
  const char *sign = "";

  if (scaled < 0)
  {
    sign = "-";
    scaled = -scaled;
  }

  return snprintf(text, textSize, "%s%ld.%06lu",
                  sign,
                  (long)(scaled / 1000000),
                  (unsigned long)(scaled % 1000000));
}

static void UartWriteString(const char *text)
{
  uint16_t len = 0;

  while (text[len] != '\0')
  {
    len++;
  }

  HAL_UART_Transmit(&huart1, (uint8_t *)text, len, HAL_MAX_DELAY);
}
#endif

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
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
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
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
