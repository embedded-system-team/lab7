/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "arm_math.h"
#include "i2c.h"
#include "usart.h"
#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  uint32_t timestamp_ms;
  float32_t raw_z;
} SensorSample_t;

typedef struct
{
  uint32_t timestamp_ms;
  float32_t raw_z;
  float32_t filtered_z;
} DspSample_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SENSOR_PERIOD_MS 10U
#define SENSOR_QUEUE_DEPTH 8U
#define DSP_QUEUE_DEPTH 8U
#define FIR_NUM_TAPS 29U
#define ENABLE_RTOS_DIAGNOSTIC_LOG 0
#define SENSOR_SAMPLE_FLAG 0x00000001U

#define LSM6DSL_ADDR_LOW 0xD4U
#define LSM6DSL_ADDR_HIGH 0xD6U
#define LSM6DSL_WHO_AM_I_REG 0x0FU
#define LSM6DSL_WHO_AM_I_VALUE 0x6AU
#define LSM6DSL_CTRL1_XL_REG 0x10U
#define LSM6DSL_CTRL3_C_REG 0x12U
#define LSM6DSL_OUTZ_L_XL_REG 0x2CU
#define LSM6DSL_CTRL1_XL_100HZ_2G 0x40U
#define LSM6DSL_CTRL3_C_BDU_IF_INC 0x44U
#define LSM6DSL_ACCEL_2G_MG_PER_LSB 0.061f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static osMessageQueueId_t sensorQueueHandle;
static osMessageQueueId_t dspQueueHandle;

static osThreadId_t sensorTaskHandle;
static osThreadId_t dspTaskHandle;
static osThreadId_t commTaskHandle;
static osTimerId_t sensorTimerHandle;

static uint16_t lsm6dslAddress;

static float32_t dspFirState[FIR_NUM_TAPS];
static const float32_t dspFirCoeffs[FIR_NUM_TAPS] = {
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

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* USER CODE BEGIN RTOS_THREAD_ATTRS */
static const osThreadAttr_t sensorTask_attributes = {
  .name = "SensorTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

static const osThreadAttr_t dspTask_attributes = {
  .name = "DSPTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};

static const osThreadAttr_t commTask_attributes = {
  .name = "CommTask",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

static const osTimerAttr_t sensorTimer_attributes = {
  .name = "SensorTimer",
};
/* USER CODE END RTOS_THREAD_ATTRS */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void SensorTask(void *argument);
static void DSPTask(void *argument);
static void CommTask(void *argument);
static void SensorTimerCallback(void *argument);
static HAL_StatusTypeDef LSM6DSL_Init(void);
static HAL_StatusTypeDef LSM6DSL_ReadAccelZ(float32_t *az_g);
static void I2C2_PrintScan(void);
static void I2C2_RecoverBus(void);
static void DiagnosticWriteString(const char *text);
static int FormatFloat6(char *text, uint32_t textSize, float32_t value);
static void UartWriteString(const char *text);

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  sensorTimerHandle = osTimerNew(SensorTimerCallback, osTimerPeriodic, NULL, &sensorTimer_attributes);
  if (sensorTimerHandle == NULL)
  {
    DiagnosticWriteString("SensorTimer create failed\r\n");
  }
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  sensorQueueHandle = osMessageQueueNew(SENSOR_QUEUE_DEPTH, sizeof(SensorSample_t), NULL);
  dspQueueHandle = osMessageQueueNew(DSP_QUEUE_DEPTH, sizeof(DspSample_t), NULL);
  if ((sensorQueueHandle == NULL) || (dspQueueHandle == NULL))
  {
    DiagnosticWriteString("RTOS queue create failed\r\n");
  }
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  sensorTaskHandle = osThreadNew(SensorTask, NULL, &sensorTask_attributes);
  dspTaskHandle = osThreadNew(DSPTask, NULL, &dspTask_attributes);
  commTaskHandle = osThreadNew(CommTask, NULL, &commTask_attributes);
  if (sensorTaskHandle == NULL)
  {
    DiagnosticWriteString("SensorTask create failed\r\n");
  }
  if (dspTaskHandle == NULL)
  {
    DiagnosticWriteString("DSPTask create failed\r\n");
  }
  if (commTaskHandle == NULL)
  {
    DiagnosticWriteString("CommTask create failed\r\n");
  }
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void SensorTask(void *argument)
{
  (void)argument;
  uint8_t printedScan = 0U;

  DiagnosticWriteString("SensorTask start\r\n");
  osDelay(100);

  while (LSM6DSL_Init() != HAL_OK)
  {
    DiagnosticWriteString("LSM6DSL init failed\r\n");
    if (printedScan == 0U)
    {
      I2C2_PrintScan();
      printedScan = 1U;
    }
    osDelay(1000);
  }

  if (sensorTimerHandle != NULL)
  {
    if (osTimerStart(sensorTimerHandle, SENSOR_PERIOD_MS) != osOK)
    {
      DiagnosticWriteString("SensorTimer start failed\r\n");
    }
  }

  for (;;)
  {
    SensorSample_t sample;
    const uint32_t flags = osThreadFlagsWait(SENSOR_SAMPLE_FLAG, osFlagsWaitAny, SENSOR_PERIOD_MS);

    if ((flags & SENSOR_SAMPLE_FLAG) == 0U)
    {
      continue;
    }

    if (LSM6DSL_ReadAccelZ(&sample.raw_z) == HAL_OK)
    {
      sample.timestamp_ms = HAL_GetTick();
      (void)osMessageQueuePut(sensorQueueHandle, &sample, 0U, 0U);
    }
  }
}

static void DSPTask(void *argument)
{
  (void)argument;
  arm_fir_instance_f32 fir;

  DiagnosticWriteString("DSPTask start\r\n");
  arm_fir_init_f32(&fir, FIR_NUM_TAPS, (float32_t *)dspFirCoeffs, dspFirState, 1U);

  for (;;)
  {
    SensorSample_t input;

    if (osMessageQueueGet(sensorQueueHandle, &input, NULL, osWaitForever) == osOK)
    {
      DspSample_t output;

      output.timestamp_ms = input.timestamp_ms;
      output.raw_z = input.raw_z;
      arm_fir_f32(&fir, &input.raw_z, &output.filtered_z, 1U);
      (void)osMessageQueuePut(dspQueueHandle, &output, 0U, osWaitForever);
    }
  }
}

static void CommTask(void *argument)
{
  (void)argument;
  char line[96];

  DiagnosticWriteString("CommTask start\r\n");
  UartWriteString("timestamp,raw_z,filtered_z\r\n");

  for (;;)
  {
    DspSample_t sample;

    if (osMessageQueueGet(dspQueueHandle, &sample, NULL, osWaitForever) == osOK)
    {
      int len = snprintf(line, sizeof(line), "%lu,", (unsigned long)sample.timestamp_ms);
      len += FormatFloat6(&line[len], (uint32_t)(sizeof(line) - (uint32_t)len), sample.raw_z);
      len += snprintf(&line[len], sizeof(line) - (uint32_t)len, ",");
      len += FormatFloat6(&line[len], (uint32_t)(sizeof(line) - (uint32_t)len), sample.filtered_z);
      len += snprintf(&line[len], sizeof(line) - (uint32_t)len, "\r\n");
      if (len > 0)
      {
        HAL_UART_Transmit(&huart1, (uint8_t *)line, (uint16_t)len, HAL_MAX_DELAY);
      }
    }
  }
}

static void SensorTimerCallback(void *argument)
{
  (void)argument;

  if (sensorTaskHandle != NULL)
  {
    (void)osThreadFlagsSet(sensorTaskHandle, SENSOR_SAMPLE_FLAG);
  }
}

static HAL_StatusTypeDef LSM6DSL_Init(void)
{
  const uint16_t addresses[] = {LSM6DSL_ADDR_LOW, LSM6DSL_ADDR_HIGH};

  DiagnosticWriteString("LSM6DSL init begin\r\n");
  I2C2_RecoverBus();

  for (uint32_t i = 0; i < (sizeof(addresses) / sizeof(addresses[0])); i++)
  {
    uint8_t whoAmI = 0U;
    char line[64];

    snprintf(line, sizeof(line), "probe LSM6DSL addr 0x%02lX\r\n",
             (unsigned long)(addresses[i] >> 1));
    DiagnosticWriteString(line);

    if (HAL_I2C_IsDeviceReady(&hi2c2, addresses[i], 1U, 10U) != HAL_OK)
    {
      DiagnosticWriteString("device not ready\r\n");
      continue;
    }

    if (HAL_I2C_Mem_Read(&hi2c2, addresses[i], LSM6DSL_WHO_AM_I_REG,
                         I2C_MEMADD_SIZE_8BIT, &whoAmI, 1U, 10U) != HAL_OK)
    {
      DiagnosticWriteString("WHO_AM_I read failed\r\n");
      continue;
    }

    snprintf(line, sizeof(line), "WHO_AM_I=0x%02lX\r\n", (unsigned long)whoAmI);
    DiagnosticWriteString(line);

    if (whoAmI == LSM6DSL_WHO_AM_I_VALUE)
    {
      uint8_t ctrl1Xl = LSM6DSL_CTRL1_XL_100HZ_2G;
      uint8_t ctrl3C = LSM6DSL_CTRL3_C_BDU_IF_INC;

      if ((HAL_I2C_Mem_Write(&hi2c2, addresses[i], LSM6DSL_CTRL3_C_REG,
                             I2C_MEMADD_SIZE_8BIT, &ctrl3C, 1U, 10U) == HAL_OK)
          && (HAL_I2C_Mem_Write(&hi2c2, addresses[i], LSM6DSL_CTRL1_XL_REG,
                                I2C_MEMADD_SIZE_8BIT, &ctrl1Xl, 1U, 10U) == HAL_OK))
      {
        lsm6dslAddress = addresses[i];
        DiagnosticWriteString("LSM6DSL init ok\r\n");
        return HAL_OK;
      }

      DiagnosticWriteString("LSM6DSL config write failed\r\n");
    }
  }

  DiagnosticWriteString("LSM6DSL init end: not found\r\n");
  return HAL_ERROR;
}

static HAL_StatusTypeDef LSM6DSL_ReadAccelZ(float32_t *az_g)
{
  uint8_t data[2];

  if (HAL_I2C_Mem_Read(&hi2c2, lsm6dslAddress, LSM6DSL_OUTZ_L_XL_REG,
                       I2C_MEMADD_SIZE_8BIT, data, sizeof(data), 100U) != HAL_OK)
  {
    return HAL_ERROR;
  }

  const int16_t raw = (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
  *az_g = ((float32_t)raw * LSM6DSL_ACCEL_2G_MG_PER_LSB) / 1000.0f;

  return HAL_OK;
}

static void I2C2_PrintScan(void)
{
  char line[96];
  const uint8_t addresses7[] = {
    0x1DU,  /* LIS3MDL, common board magnetometer address */
    0x1EU,
    0x29U,  /* VL53L0X */
    0x5CU,  /* LPS22HB/LPS22HH, common pressure address */
    0x5DU,
    0x5FU,  /* HTS221 */
    0x6AU,  /* LSM6DSL */
    0x6BU
  };
  uint8_t found = 0U;

  DiagnosticWriteString("I2C2 probe begin\r\n");

  for (uint32_t i = 0U; i < (sizeof(addresses7) / sizeof(addresses7[0])); i++)
  {
    const uint16_t addr7 = addresses7[i];
    const uint16_t devAddr = (uint16_t)(addr7 << 1);

    if (HAL_I2C_IsDeviceReady(&hi2c2, devAddr, 1U, 10U) == HAL_OK)
    {
      uint8_t whoAmI = 0U;
      int len = snprintf(line, sizeof(line), "I2C2 ACK 0x%02lX",
                         (unsigned long)addr7);

      if (HAL_I2C_Mem_Read(&hi2c2, devAddr, LSM6DSL_WHO_AM_I_REG,
                           I2C_MEMADD_SIZE_8BIT, &whoAmI, 1U, 10U) == HAL_OK)
      {
        len += snprintf(&line[len], sizeof(line) - (uint32_t)len,
                        " reg0F=0x%02lX", (unsigned long)whoAmI);
      }

      len += snprintf(&line[len], sizeof(line) - (uint32_t)len, "\r\n");
      DiagnosticWriteString(line);
      found = 1U;
    }
  }

  if (found == 0U)
  {
    DiagnosticWriteString("I2C2 probe found no known devices\r\n");
  }

  DiagnosticWriteString("I2C2 probe end\r\n");
}

static void I2C2_RecoverBus(void)
{
  if (HAL_I2C_GetState(&hi2c2) != HAL_I2C_STATE_READY)
  {
    (void)HAL_I2C_DeInit(&hi2c2);
    (void)HAL_I2C_Init(&hi2c2);
    (void)HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE);
    (void)HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0);
  }
}

static void DiagnosticWriteString(const char *text)
{
#if ENABLE_RTOS_DIAGNOSTIC_LOG
  UartWriteString(text);
#else
  (void)text;
#endif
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

/* USER CODE END Application */

