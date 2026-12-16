/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @version        : v1.0_Cube
  * @brief          : Usb device for Virtual Com Port.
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
#include "usbd_cdc_if.h"

/* USER CODE BEGIN INCLUDE */
#include "blackbox_protocolo.h"
#include "control.h"
#include "main.h"
#include "motors.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h> /* strcasecmp() */
/* USER CODE END INCLUDE */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief Usb device library.
  * @{
  */

/** @addtogroup USBD_CDC_IF
  * @{
  */

/** @defgroup USBD_CDC_IF_Private_TypesDefinitions USBD_CDC_IF_Private_TypesDefinitions
  * @brief Private types.
  * @{
  */

/* USER CODE BEGIN PRIVATE_TYPES */

/* USER CODE END PRIVATE_TYPES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Defines USBD_CDC_IF_Private_Defines
  * @brief Private defines.
  * @{
  */

/* USER CODE BEGIN PRIVATE_DEFINES */
/* USER CODE END PRIVATE_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Macros USBD_CDC_IF_Private_Macros
  * @brief Private macros.
  * @{
  */

/* USER CODE BEGIN PRIVATE_MACRO */

/* USER CODE END PRIVATE_MACRO */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Variables USBD_CDC_IF_Private_Variables
  * @brief Private variables.
  * @{
  */
/* Create buffer for reception and transmission           */
/* It's up to user to redefine and/or remove those define */
/** Received data over USB are stored in this buffer      */
uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];

/** Data to send over USB CDC are stored in this buffer   */
uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

/* USER CODE BEGIN PRIVATE_VARIABLES */
static char orden_usb[48];
static unsigned int longitud_orden_usb;
static bool descartar_orden_usb;
static volatile bool orden_usb_lista;
static uint8_t respuesta_usb[BLACKBOX_TAM_RESPUESTA];
static uint16_t longitud_respuesta_usb;
static uint32_t prueba_motor_fin; /* tick en que expira el pulso manual (0 = inactivo) */
_Static_assert(sizeof(respuesta_usb) <= APP_TX_DATA_SIZE, "el bloque debe caber en CDC TX");
/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_Exported_Variables
  * @brief Public variables.
  * @{
  */

extern USBD_HandleTypeDef hUsbDeviceFS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_FunctionPrototypes USBD_CDC_IF_Private_FunctionPrototypes
  * @brief Private functions declaration.
  * @{
  */

static int8_t CDC_Init_FS(void);
static int8_t CDC_DeInit_FS(void);
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length);
static int8_t CDC_Receive_FS(uint8_t* pbuf, uint32_t *Len);
static int8_t CDC_TransmitCplt_FS(uint8_t *pbuf, uint32_t *Len, uint8_t epnum);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */
/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

/**
  * @}
  */

USBD_CDC_ItfTypeDef USBD_Interface_fops_FS =
{
  CDC_Init_FS,
  CDC_DeInit_FS,
  CDC_Control_FS,
  CDC_Receive_FS,
  CDC_TransmitCplt_FS
};

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  Initializes the CDC media low layer over the FS USB IP
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Init_FS(void)
{
  /* USER CODE BEGIN 3 */
  orden_usb_lista = false;
  longitud_orden_usb = 0;
  descartar_orden_usb = false;
  /* Set Application Buffers */
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
  return (USBD_OK);
  /* USER CODE END 3 */
}

/**
  * @brief  DeInitializes the CDC media low layer
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_DeInit_FS(void)
{
  /* USER CODE BEGIN 4 */
  return (USBD_OK);
  /* USER CODE END 4 */
}

/**
  * @brief  Manage the CDC class requests
  * @param  cmd: Command code
  * @param  pbuf: Buffer containing command data (request parameters)
  * @param  length: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length)
{
  /* USER CODE BEGIN 5 */
  switch(cmd)
  {
    case CDC_SEND_ENCAPSULATED_COMMAND:

    break;

    case CDC_GET_ENCAPSULATED_RESPONSE:

    break;

    case CDC_SET_COMM_FEATURE:

    break;

    case CDC_GET_COMM_FEATURE:

    break;

    case CDC_CLEAR_COMM_FEATURE:

    break;

  /*******************************************************************************/
  /* Line Coding Structure                                                       */
  /*-----------------------------------------------------------------------------*/
  /* Offset | Field       | Size | Value  | Description                          */
  /* 0      | dwDTERate   |   4  | Number |Data terminal rate, in bits per second*/
  /* 4      | bCharFormat |   1  | Number | Stop bits                            */
  /*                                        0 - 1 Stop bit                       */
  /*                                        1 - 1.5 Stop bits                    */
  /*                                        2 - 2 Stop bits                      */
  /* 5      | bParityType |  1   | Number | Parity                               */
  /*                                        0 - None                             */
  /*                                        1 - Odd                              */
  /*                                        2 - Even                             */
  /*                                        3 - Mark                             */
  /*                                        4 - Space                            */
  /* 6      | bDataBits  |   1   | Number Data bits (5, 6, 7, 8 or 16).          */
  /*******************************************************************************/
    case CDC_SET_LINE_CODING:

    break;

    case CDC_GET_LINE_CODING:

    break;

    case CDC_SET_CONTROL_LINE_STATE:

    break;

    case CDC_SEND_BREAK:

    break;

  default:
    break;
  }

  return (USBD_OK);
  /* USER CODE END 5 */
}

/**
  * @brief  Data received over USB OUT endpoint are sent over CDC interface
  *         through this function.
  *
  *         @note
  *         This function will issue a NAK packet on any OUT packet received on
  *         USB endpoint until exiting this function. If you exit this function
  *         before transfer is complete on CDC interface (ie. using DMA controller)
  *         it will result in receiving more data while previous ones are still
  *         not sent.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Receive_FS(uint8_t* Buf, uint32_t *Len)
{
  /* USER CODE BEGIN 6 */
  for (uint32_t i = 0; i < *Len && !orden_usb_lista; i++)
  {
    const uint8_t byte = Buf[i];
    if (byte == '\r' || byte == '\n')
    {
      if (!descartar_orden_usb && longitud_orden_usb != 0)
      {
        orden_usb[longitud_orden_usb] = '\0';
        orden_usb_lista = true;
      }
      longitud_orden_usb = 0;
      descartar_orden_usb = false;
    }
    else if (byte == 0 || longitud_orden_usb == sizeof(orden_usb) - 1)
    {
      descartar_orden_usb = true;
    }
    else if (!descartar_orden_usb)
    {
      orden_usb[longitud_orden_usb++] = (char)byte;
    }
  }
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);
  return (USBD_OK);
  /* USER CODE END 6 */
}

/**
  * @brief  CDC_Transmit_FS
  *         Data to send over USB IN endpoint are sent over CDC interface
  *         through this function.
  *         @note
  *
  *
  * @param  Buf: Buffer of data to be sent
  * @param  Len: Number of data to be sent (in bytes)
  * @retval USBD_OK if all operations are OK else USBD_FAIL or USBD_BUSY
  */
uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 7 */
  HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
  const USBD_CDC_HandleTypeDef *hcdc = hUsbDeviceFS.pClassData;
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || hcdc == NULL || Len > sizeof(UserTxBufferFS))
  {
    result = USBD_FAIL;
  }
  else if (hcdc->TxState != 0U)
  {
    result = USBD_BUSY;
  }
  else
  {
    /* El CDC conserva su copia hasta terminar la transferencia. */
    memcpy(UserTxBufferFS, Buf, Len);
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, Len);
    result = USBD_CDC_TransmitPacket(&hUsbDeviceFS);
  }
  HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
  /* USER CODE END 7 */
  return result;
}

/**
  * @brief  CDC_TransmitCplt_FS
  *         Data transmitted callback
  *
  *         @note
  *         This function is IN transfer complete callback used to inform user that
  *         the submitted Data is successfully sent over USB.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_TransmitCplt_FS(uint8_t *Buf, uint32_t *Len, uint8_t epnum)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 13 */
  UNUSED(Buf);
  UNUSED(Len);
  UNUSED(epnum);
  /* USER CODE END 13 */
  return result;
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */
static const char AYUDA_USB[] =
  "Comandos USB:\r\n"
  "  HELP             muestra esta ayuda\r\n"
  "  <motor> <u>      acciona el motor 1..4 con DShot 0..2047 durante 1 s\r\n"
  "  0                para los cuatro motores\r\n"
  "  bb status        estado de la captura Blackbox\r\n"
  "  bb read <offset> descarga un bloque de la Blackbox\r\n";

static uint16_t procesar_orden_usb(const char *orden, char *salida, size_t cap)
{
  while (*orden == ' ' || *orden == '\t')
  {
    orden++;
  }
  if (strcasecmp(orden, "help") == 0)
  {
    memcpy(salida, AYUDA_USB, sizeof(AYUDA_USB) - 1U);
    return (uint16_t)(sizeof(AYUDA_USB) - 1U);
  }
  if (strcmp(orden, "0") == 0)
  {
    prueba_motor_fin = 0U;
    control_onoff(0);
    return (uint16_t)snprintf(salida, cap, "OK motores parados\r\n");
  }
  if (strcmp(orden, "bb status") == 0)
  {
    return blackbox_formatear_estado(salida, cap);
  }
  uint32_t offset;
  if (strncmp(orden, "bb ", 3) == 0 && blackbox_parsear_offset(orden + 3, &offset))
  {
    if (prueba_motor_fin != 0U || control_leer().armado)
    {
      return (uint16_t)snprintf(salida, cap, "B ERROR motores_activos\n");
    }
    return blackbox_formatear_bloque(offset, salida, cap);
  }

  /* "<motor> <u>": prueba manual de un motor durante 1 s */
  char *fin;
  const long motor = strtol(orden, &fin, 10);
  if (fin != orden && (*fin == ' ' || *fin == '\t') && motor >= 1 && motor <= 4)
  {
    const char *arg = fin;
    const float u = strtof(arg, &fin);
    while (*fin == ' ' || *fin == '\t')
    {
      fin++;
    }
    if (fin != arg && *fin == '\0' && u >= 0.0f && u <= 2047.0f)
    {
      control_onoff(0);
      motors_set((uint8_t)motor, u);
      prueba_motor_fin = (u > 0.0f) ? (HAL_GetTick() + 1000U) : 0U;
      return (uint16_t)snprintf(salida, cap, "OK M%ld = %.0f\r\n", motor, u);
    }
  }
  return (uint16_t)snprintf(salida, cap, "Comando desconocido. Escribe HELP\r\n");
}

/* SPI, CRC y órdenes USB en el bucle principal. */
void CDC_Atender_FS(void)
{
  if (prueba_motor_fin != 0U && (int32_t)(HAL_GetTick() - prueba_motor_fin) >= 0)
  {
    prueba_motor_fin = 0U;
    motors_stop();
  }
  if (longitud_respuesta_usb == 0 && orden_usb_lista)
  {
    char orden[sizeof(orden_usb)];
    HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
    const bool recibida = orden_usb_lista;
    memcpy(orden, orden_usb, sizeof(orden));
    orden_usb_lista = false;
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);

    if (recibida)
    {
      longitud_respuesta_usb = procesar_orden_usb(orden, (char *)respuesta_usb, sizeof(respuesta_usb));
    }
  }
  if (longitud_respuesta_usb != 0 &&
      CDC_Transmit_FS(respuesta_usb, longitud_respuesta_usb) != USBD_BUSY)
  {
    longitud_respuesta_usb = 0;
  }
}
/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */
