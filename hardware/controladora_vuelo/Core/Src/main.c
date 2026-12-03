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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Fusion.h"
#include "icm-42688.h"
#include "spi_driver.h"
#include "timebase.h"
#include "usbd_cdc_if.h"
#include "xensiv_dps3xx.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define IMU_SAMPLE_INTERVAL_US 1000U /* ICM42688-P reset ODR */
#define IMU_READY_POLL_US 250U
/* Sensitivities at the ICM-42688-P reset ranges of ±16 g and ±2000 °/s. */
#define IMU_ACCEL_COUNTS_PER_G 2048.0f
#define IMU_GYRO_COUNTS_PER_DEG_S 16.4f
#define IMU_GYRO_RANGE_DEG_S 2000.0f
#define SERIAL_REPORT_INTERVAL_MS 100U
#define DPS310_SETTLING_SAMPLES 10U
#define DPS310_I2C_TIMEOUT_MS 5U
#define DPS310_REG_ID 0x0DU
#define DPS310_ID 0x10U
#define DPS310_REG_RESET 0x0CU
#define DPS310_RESET_COMMAND 0x09U
#define DPS310_REG_MEAS_CFG 0x08U
#define DPS310_STARTUP_READY 0xC0U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c2;

SPI_HandleTypeDef hspi3;

/* USER CODE BEGIN PV */
static icm42688_t imu;
static FusionAhrs imu_ahrs;
static FusionBias imu_gyro_bias;
static xensiv_dps3xx_t dps310;
icm42688_data_t imu_data; /* Valores brutos para observar en el depurador. */
volatile int imu_init_result = -1;
volatile int imu_read_result = -1;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_SPI3_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void init_imu_attitude(void)
{
  FusionAhrsSettings settings = fusionAhrsDefaultSettings;
  settings.sampleRate = 1000000.0f / IMU_SAMPLE_INTERVAL_US;
  settings.gyroscopeRange = IMU_GYRO_RANGE_DEG_S;
  settings.accelerationRejection = 10.0f;
  settings.rejectionTimeout = 5.0f;
  FusionAhrsInitialise(&imu_ahrs);
  FusionAhrsSetSettings(&imu_ahrs, &settings);

  FusionBiasSettings bias_settings = fusionBiasDefaultSettings;
  bias_settings.sampleRate = settings.sampleRate;
  FusionBiasInitialise(&imu_gyro_bias);
  FusionBiasSetSettings(&imu_gyro_bias, &bias_settings);
}

static void update_imu_attitude(uint32_t elapsed_us)
{
  const FusionVector accelerometer = {.axis = {
    imu_data.accel_x / IMU_ACCEL_COUNTS_PER_G,
    imu_data.accel_y / IMU_ACCEL_COUNTS_PER_G,
    imu_data.accel_z / IMU_ACCEL_COUNTS_PER_G,
  }};
  const FusionVector gyroscope = {.axis = {
    imu_data.gyro_x / IMU_GYRO_COUNTS_PER_DEG_S,
    imu_data.gyro_y / IMU_GYRO_COUNTS_PER_DEG_S,
    imu_data.gyro_z / IMU_GYRO_COUNTS_PER_DEG_S,
  }};

  FusionAhrsSetSamplePeriod(&imu_ahrs, elapsed_us * 0.000001f);
  FusionAhrsUpdateNoMagnetometer(&imu_ahrs, FusionBiasUpdate(&imu_gyro_bias, gyroscope), accelerometer);
}

static cy_rslt_t dps310_bus_read(void *context, uint16_t timeout, uint8_t address, uint8_t reg,
                               uint8_t *data, uint8_t length)
{
  const HAL_StatusTypeDef status = HAL_I2C_Mem_Read(context, (uint16_t)address << 1, reg,
                                                   I2C_MEMADD_SIZE_8BIT, data, length, timeout);
  if (status != HAL_OK)
  {
    /* The vendor driver decodes the calibration buffer even if the read failed. */
    memset(data, 0, length);
  }
  return (cy_rslt_t)status;
}

static cy_rslt_t dps310_bus_write(void *context, uint16_t timeout, uint8_t address, uint8_t reg,
                                uint8_t *data, uint8_t length)
{
  return (cy_rslt_t)HAL_I2C_Mem_Write(context, (uint16_t)address << 1, reg,
                                     I2C_MEMADD_SIZE_8BIT, data, length, timeout);
}

static cy_rslt_t dps310_delay(uint32_t delay_ms)
{
  HAL_Delay(delay_ms);
  return CY_RSLT_SUCCESS;
}

static cy_rslt_t init_barometer(void)
{
  const xensiv_dps3xx_i2c_comm_t port = {
    .read = dps310_bus_read,
    .write = dps310_bus_write,
    .delay = dps310_delay,
    .context = &hi2c2,
  };
  uint8_t address = XENSIV_DPS3XX_I2C_ADDR_ALT;
  for (; address <= XENSIV_DPS3XX_I2C_ADDR_DEFAULT; ++address)
  {
    uint8_t id;
    if (port.read(port.context, DPS310_I2C_TIMEOUT_MS, address, DPS310_REG_ID, &id, 1) == CY_RSLT_SUCCESS &&
        id == DPS310_ID)
    {
      break;
    }
  }
  uint8_t reset_command = DPS310_RESET_COMMAND;
  if (address > XENSIV_DPS3XX_I2C_ADDR_DEFAULT ||
      port.write(port.context, DPS310_I2C_TIMEOUT_MS, address, DPS310_REG_RESET, &reset_command, 1) != CY_RSLT_SUCCESS)
  {
    return HAL_ERROR;
  }

  HAL_Delay(45U); /* The sensor needs up to 40 ms to load its calibration coefficients. */
  uint8_t ready;
  if (port.read(port.context, DPS310_I2C_TIMEOUT_MS, address, DPS310_REG_MEAS_CFG, &ready, 1) != CY_RSLT_SUCCESS ||
      (ready & DPS310_STARTUP_READY) != DPS310_STARTUP_READY)
  {
    return XENSIV_DPS3XX_RSLT_ERR_DATA_NOT_READY;
  }
  cy_rslt_t status = xensiv_dps3xx_init_i2c(&dps310, &port, (xensiv_dps3xx_i2c_addr_t)address);
  if (status != CY_RSLT_SUCCESS)
  {
    return status;
  }
  xensiv_dps3xx_config_t config = {
    .dev_mode = XENSIV_DPS3XX_MODE_IDLE,
    .pressure_rate = XENSIV_DPS3XX_RATE_32,
    .temperature_rate = XENSIV_DPS3XX_RATE_32,
    .pressure_oversample = XENSIV_DPS3XX_OVERSAMPLE_8,
    .temperature_oversample = XENSIV_DPS3XX_OVERSAMPLE_1,
    .data_timeout = 1U,
    .i2c_timeout = DPS310_I2C_TIMEOUT_MS,
  };
  status = xensiv_dps3xx_set_config(&dps310, &config);
  if (status != CY_RSLT_SUCCESS)
  {
    return status;
  }
  config.dev_mode = XENSIV_DPS3XX_MODE_BACKGROUND_ALL;
  return xensiv_dps3xx_set_config(&dps310, &config);
}

static int format_barometer(char *message, size_t size, cy_rslt_t init_status)
{
  static float reference_hpa;
  static unsigned int settling_samples;
  if (init_status != CY_RSLT_SUCCESS)
  {
    return snprintf(message, size, "BARO init_error=0x%08lX\r\n", (unsigned long)init_status);
  }

  float pressure_hpa, temperature_c;
  const cy_rslt_t status = xensiv_dps3xx_read(&dps310, &pressure_hpa, &temperature_c);
  if (status != CY_RSLT_SUCCESS)
  {
    return snprintf(message, size, "BARO read_error=0x%08lX\r\n", (unsigned long)status);
  }
  if (!(pressure_hpa >= 300.0f && pressure_hpa <= 1200.0f && temperature_c >= -40.0f && temperature_c <= 85.0f))
  {
    return snprintf(message, size, "BARO invalid_reading\r\n");
  }
  if (reference_hpa == 0.0f && ++settling_samples >= DPS310_SETTLING_SAMPLES)
  {
    reference_hpa = pressure_hpa;
  }
  const bool zeroed = reference_hpa > 0.0f;
  const float height_m = zeroed ? 44330.0f * (1.0f - powf(pressure_hpa / reference_hpa, 0.190295f)) : 0.0f;
  return snprintf(message, size, "BARO id=0x%02X status=%d pressure_pa=%.2f temp_c=%.2f height_m=%.2f\r\n",
                  DPS310_ID, zeroed ? 0 : 1, pressure_hpa * 100.0f, temperature_c, height_m);
}

static void report_sensors(cy_rslt_t barometer_init_status)
{
  /* USB keeps the last submitted buffer until the transfer completes. */
  static char messages[2][288];
  static unsigned int slot;
  char *message = messages[slot];
  int length;

  if (imu.id_read_result == 0 && imu_init_result == ICM42688_OK &&
      imu_read_result == ICM42688_OK)
  {
    const FusionQuaternion quaternion = FusionAhrsGetQuaternion(&imu_ahrs);
    const FusionEuler euler = FusionQuaternionToEuler(quaternion);
    length = snprintf(message, sizeof(messages[0]),
                      "IMU WHO_AM_I=0x%02X accel_raw=(%d,%d,%d) gyro_raw=(%d,%d,%d)\r\n"
                      "ATT quat=(%.6f,%.6f,%.6f,%.6f) euler_deg=(%.2f,%.2f,%.2f)\r\n",
                      (unsigned int)imu.who_am_i,
                      imu_data.accel_x, imu_data.accel_y, imu_data.accel_z,
                      imu_data.gyro_x, imu_data.gyro_y, imu_data.gyro_z,
                      quaternion.element.w, quaternion.element.x, quaternion.element.y, quaternion.element.z,
                      euler.angle.roll, euler.angle.pitch, euler.angle.yaw);
  }
  else
  {
    length = snprintf(message, sizeof(messages[0]),
                      "IMU WHO_AM_I=0x%02X id_rc=%d init=%d read=%d\r\n",
                      (unsigned int)imu.who_am_i, imu.id_read_result, imu_init_result, imu_read_result);
  }

  if (length > 0 && (size_t)length < sizeof(messages[0]))
  {
    const int extra = format_barometer(message + length, sizeof(messages[0]) - (size_t)length,
                                       barometer_init_status);
    length = extra >= 0 ? length + extra : extra;
  }
  if (length > 0 && (size_t)length < sizeof(messages[0]) &&
      CDC_Transmit_FS((uint8_t *)message, (uint16_t)length) == USBD_OK)
  {
    slot ^= 1U;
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
  MX_USB_DEVICE_Init();
  MX_ADC1_Init();
  MX_SPI3_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  imu.bus.read = spi_read_wrapper;
  imu.bus.write = spi_write_wrapper;
  imu_init_result = icm42688_init(&imu);
  init_imu_attitude();
  const cy_rslt_t barometer_init_status = init_barometer();
  timebase_init();
  uint32_t last_imu_poll = micros();
  uint32_t last_imu_sample = last_imu_poll;
  uint32_t last_report = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    const uint32_t sample_tick = micros();
    if (imu_init_result == ICM42688_OK && sample_tick - last_imu_poll >= IMU_READY_POLL_US)
    {
      last_imu_poll = sample_tick;
      bool ready = false;
      const int status = icm42688_data_ready(&imu, &ready);
      if (status != ICM42688_OK)
      {
        imu_read_result = status;
      }
      else if (ready)
      {
        const int previous_read_result = imu_read_result;
        imu_read_result = icm42688_read_all(&imu, &imu_data);
        if (imu_read_result == ICM42688_OK)
        {
          const uint32_t elapsed_us = sample_tick - last_imu_sample;
          const uint32_t period = previous_read_result == ICM42688_OK &&
                                  elapsed_us <= 2U * IMU_SAMPLE_INTERVAL_US
                                  ? elapsed_us : IMU_SAMPLE_INTERVAL_US;
          last_imu_sample = sample_tick;
          update_imu_attitude(period);
        }
      }
      else if (sample_tick - last_imu_sample >= 100000U)
      {
        imu_read_result = ICM42688_ERR_READY_TIMEOUT;
      }
    }
    const uint32_t now = HAL_GetTick();
    if (now - last_report >= SERIAL_REPORT_INTERVAL_MS)
    {
      last_report = now;
      report_sensors(barometer_init_status);
    }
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi3.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */
  /* Drive the idle SCK level before asserting the sensor's chip select. */
  __HAL_SPI_ENABLE(&hspi3);
  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : GYRO_CS_Pin */
  GPIO_InitStruct.Pin = GYRO_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GYRO_CS_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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
