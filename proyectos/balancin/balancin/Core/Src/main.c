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
#include "control.h"
#include "estado.h"
#include "motors.h"
#include "usbd_cdc_if.h"
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PERIODO_TEL_MS 5U         /* línea TEL a 200 Hz */
#define RAD_A_GRADOS 57.29577951f /* 180 / pi */
/* Entrar en DFU sin BOOT: se deja esta marca en un registro de backup del RTC (sobrevive al
 * reset), se reinicia y, al arrancar, main() salta al bootloader de sistema de la STM32. */
#define DFU_MARCA       0xDF00B007u
#define DFU_SISTEMA     0x1FFF0000u /* bootloader de sistema (ROM) del STM32F405 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c2;

SPI_HandleTypeDef hspi3;

/* USER CODE BEGIN PV */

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
/* DFU sin BOOT ---------------------------------------------------------------*/
static volatile bool dfu_pedido; /* lo pone la orden "dfu" (interrupción del USB) */

void dfu_pedir(void)
{
  dfu_pedido = true;
}

/* Al arrancar, antes de HAL_Init(): si está la marca, la borra y salta al bootloader DFU. */
static void dfu_saltar_si_toca(void)
{
  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess(); /* acceso a los registros de backup del RTC */
  if (RTC->BKP0R != DFU_MARCA)
  {
    return; /* arranque normal */
  }
  RTC->BKP0R = 0U; /* la próxima vez, arranque normal */

  /* Con el micro recién reiniciado no hay periféricos ni interrupciones en marcha: */
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_SYSCFG_REMAPMEMORY_SYSTEMFLASH();                     /* la ROM del bootloader en 0x0 */
  __set_MSP(*(volatile uint32_t *)DFU_SISTEMA);                /* su pila */
  void (*bootloader)(void) = (void (*)(void))(*(volatile uint32_t *)(DFU_SISTEMA + 4U));
  bootloader();                                                /* no vuelve */
}

/* En el bucle principal: si se pidió DFU y el control está apagado, deja la marca y reinicia. */
static void dfu_atender(void)
{
  if (!dfu_pedido)
  {
    return;
  }
  dfu_pedido = false;
  if (control_leer().armado)
  {
    return; /* nunca con los motores en marcha */
  }
  motors_stop();
  HAL_Delay(20);           /* que salgan las tramas de parada */
  RTC->BKP0R = DFU_MARCA;
  NVIC_SystemReset();
}

/* Telemetría por USB --------------------------------------------------------*/

/* Envía una línea con formato printf. El USB usa el búfer hasta terminar de
 * enviarlo, así que se alternan dos. Si el USB está ocupado, la línea se
 * descarta (no bloquea). */
static void enviar_linea(const char *formato, ...)
{
  static char buffers[2][192];
  static unsigned int turno;
  char *linea = buffers[turno];

  va_list args;
  va_start(args, formato);
  const int longitud = vsnprintf(linea, sizeof(buffers[0]), formato, args);
  va_end(args);

  if (longitud > 0 && (size_t)longitud < sizeof(buffers[0]) &&
      CDC_Transmit_FS((uint8_t *)linea, (uint16_t)longitud) == USBD_OK)
  {
    turno ^= 1U;
  }
}

/* TEL: estado global en una línea.
 *   t (ms), arm (0/1), ang = roll, pitch, yaw (°), vel = p, q, r (°/s),
 *   ref = referencia de roll (°), tau = par pedido (N·m),
 *   u = consignas DShot de M1 y M3, rpm = los cuatro motores,
 *   k = ganancias del PID en uso (Kp, Ki, Kd, β). */
static void enviar_tel(void)
{
  const control_tel_t c = control_leer();
  const estado_t e = estado_leer();
  enviar_linea("TEL t=%lu arm=%d ang=(%.2f,%.2f,%.2f) vel=(%.2f,%.2f,%.2f) "
               "ref=%.2f tau=%.4f u=(%.0f,%.0f) rpm=(%.0f,%.0f,%.0f,%.0f) "
               "k=(%.4f,%.4f,%.4f,%.3f)\r\n",
               (unsigned long)c.t_ms, c.armado ? 1 : 0,
               e.roll * RAD_A_GRADOS, e.pitch * RAD_A_GRADOS, e.yaw * RAD_A_GRADOS,
               e.p * RAD_A_GRADOS, e.q * RAD_A_GRADOS, e.r * RAD_A_GRADOS,
               c.roll_ref * RAD_A_GRADOS, c.tau_ref, c.u1, c.u3,
               motors_rpm(1), motors_rpm(2), motors_rpm(3), motors_rpm(4),
               c.ganancias.kp, c.ganancias.ki, c.ganancias.kd, c.ganancias.beta);
}

/* true si han pasado periodo_ms desde *ultimo (y lo actualiza). */
static bool pasaron_ms(uint32_t *ultimo, uint32_t periodo_ms)
{
  const uint32_t ahora = HAL_GetTick();
  if (ahora - *ultimo < periodo_ms)
  {
    return false;
  }
  *ultimo = ahora;
  return true;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  dfu_saltar_si_toca(); /* lo primero: si se pidió DFU, al bootloader */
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
  motors_init();       /* los cuatro motores empiezan parados */
  control_init();      /* control desarmado */
  (void)estado_init(); /* lo último: desde aquí, GYRO_INT llama a estado_actualizar() y control_paso() */
  uint32_t ultimo_envio = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    dfu_atender(); /* orden "dfu" por USB */

    /* Telemetría: una línea TEL cada 5 ms. */
    if (pasaron_ms(&ultimo_envio, PERIODO_TEL_MS))
    {
      enviar_tel();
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

  /*Configure GPIO pin : GYRO_INT_Pin */
  GPIO_InitStruct.Pin = GYRO_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GYRO_INT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : GYRO_CS_Pin */
  GPIO_InitStruct.Pin = GYRO_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GYRO_CS_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(GYRO_INT_EXTI_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(GYRO_INT_EXTI_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* Interrupción de dato listo de la IMU (GYRO_INT, PC3, 1 kHz). */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GYRO_INT_Pin)
  {
    estado_actualizar(); /* nueva muestra de la IMU y orientación */
    control_paso();      /* un paso del lazo con esa muestra */
  }
}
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
