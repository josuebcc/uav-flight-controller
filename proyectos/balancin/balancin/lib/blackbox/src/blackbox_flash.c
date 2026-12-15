/* SPDX-License-Identifier: MIT
 * Protocolo SPI NOR adaptado de SFUD.
 * Copyright (c) 2016-2018 Armink (armink.ztl@gmail.com)
 * Fuente: https://github.com/armink/SFUD/blob/6b4bef82e6c603b783a17968f1b75da89cc5e2f8/sfud/src/sfud.c
 * Licencia incluida en ../LICENSE.SFUD.
 */
#include "blackbox_flash.h"
#include "stm32f4xx_hal.h"

/* GEPRCF405: W25Q128FV en SPI2 (PB13/PB14/PB15), /CS en PB12. */
#define FLASH_CS GPIO_PIN_12
#define SPI_TIMEOUT_MS 10U

enum {
    SFUD_CMD_JEDEC_ID = 0x9FU,
    SFUD_CMD_READ_STATUS_REGISTER = 0x05U,
    SFUD_CMD_WRITE_ENABLE = 0x06U,
    SFUD_CMD_READ_DATA = 0x03U,
    SFUD_CMD_PAGE_PROGRAM = 0x02U,
    SFUD_CMD_BLOCK_ERASE_64K = 0xD8U,
    SFUD_STATUS_REGISTER_BUSY = 0x01U,
    SFUD_STATUS_REGISTER_WEL = 0x02U,
    W25Q128_PROTECCION_BLOQUE = 0x1CU,
};

static SPI_HandleTypeDef spi;

static bool transferencia(const uint8_t *orden, uint16_t n_orden, const void *tx, void *rx,
                          uint16_t longitud)
{
    HAL_GPIO_WritePin(GPIOB, FLASH_CS, GPIO_PIN_RESET);
    HAL_StatusTypeDef estado = HAL_SPI_Transmit(&spi, orden, n_orden, SPI_TIMEOUT_MS);
    if (estado == HAL_OK && tx != NULL)
    {
        estado = HAL_SPI_Transmit(&spi, tx, longitud, SPI_TIMEOUT_MS);
    }
    if (estado == HAL_OK && rx != NULL)
    {
        estado = HAL_SPI_Receive(&spi, rx, longitud, SPI_TIMEOUT_MS);
    }
    HAL_GPIO_WritePin(GPIOB, FLASH_CS, GPIO_PIN_SET);
    return estado == HAL_OK;
}

bool blackbox_flash_iniciar(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, FLASH_CS, GPIO_PIN_SET);
    GPIO_InitTypeDef gpio = {
        .Pin = FLASH_CS, .Mode = GPIO_MODE_OUTPUT_PP, .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_HIGH,
    };
    HAL_GPIO_Init(GPIOB, &gpio);
    gpio.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &gpio);
    spi.Instance = SPI2;
    spi.Init = (SPI_InitTypeDef){
        .Mode = SPI_MODE_MASTER, .Direction = SPI_DIRECTION_2LINES,
        .DataSize = SPI_DATASIZE_8BIT, .CLKPolarity = SPI_POLARITY_LOW,
        .CLKPhase = SPI_PHASE_1EDGE, .NSS = SPI_NSS_SOFT,
        .BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4, .FirstBit = SPI_FIRSTBIT_MSB,
        .TIMode = SPI_TIMODE_DISABLE, .CRCCalculation = SPI_CRCCALCULATION_DISABLE,
    };
    if (HAL_SPI_Init(&spi) != HAL_OK)
    {
        return false;
    }

    uint8_t id[3] = {0};
    const uint8_t jedec = SFUD_CMD_JEDEC_ID;
    return transferencia(&jedec, 1, NULL, id, sizeof(id)) &&
           id[0] == 0xEFU && id[1] == 0x40U && id[2] == 0x18U;
}

static bool leer_estado(uint8_t *estado)
{
    const uint8_t orden = SFUD_CMD_READ_STATUS_REGISTER;
    *estado = 0;
    return transferencia(&orden, 1, NULL, estado, 1);
}

bool blackbox_flash_ocupada(bool *ocupada)
{
    uint8_t estado;
    const bool recibido = leer_estado(&estado);
    *ocupada = (estado & SFUD_STATUS_REGISTER_BUSY) != 0;
    return recibido;
}

static bool habilitar_escritura(void)
{
    const uint8_t orden = SFUD_CMD_WRITE_ENABLE;
    uint8_t estado;
    return transferencia(&orden, 1, NULL, NULL, 0) && leer_estado(&estado) &&
           (estado & SFUD_STATUS_REGISTER_WEL) != 0 &&
           (estado & (SFUD_STATUS_REGISTER_BUSY | W25Q128_PROTECCION_BLOQUE)) == 0;
}

/* La W25Q128 usa la variante de 24 bits de make_address_byte_array() de SFUD. */
static void preparar_orden(uint8_t orden[4], uint8_t codigo, uint32_t direccion)
{
    orden[0] = codigo;
    orden[1] = (uint8_t)(direccion >> 16);
    orden[2] = (uint8_t)(direccion >> 8);
    orden[3] = (uint8_t)direccion;
}

bool blackbox_flash_leer(uint32_t direccion, void *datos, uint16_t longitud)
{
    if (direccion >= BLACKBOX_FLASH_CAPACIDAD || longitud > BLACKBOX_FLASH_CAPACIDAD - direccion)
    {
        return false;
    }
    uint8_t orden[4];
    preparar_orden(orden, SFUD_CMD_READ_DATA, direccion);
    return transferencia(orden, sizeof(orden), NULL, datos, longitud);
}

bool blackbox_flash_borrar(uint32_t direccion)
{
    if (direccion >= BLACKBOX_FLASH_CAPACIDAD || direccion % BLACKBOX_FLASH_BLOQUE != 0)
    {
        return false;
    }
    uint8_t orden[4];
    preparar_orden(orden, SFUD_CMD_BLOCK_ERASE_64K, direccion);
    return habilitar_escritura() && transferencia(orden, sizeof(orden), NULL, NULL, 0);
}

bool blackbox_flash_escribir(uint32_t direccion, const void *datos, uint16_t longitud)
{
    if (direccion >= BLACKBOX_FLASH_CAPACIDAD || longitud == 0 ||
        longitud > BLACKBOX_FLASH_PAGINA - direccion % BLACKBOX_FLASH_PAGINA)
    {
        return false;
    }
    uint8_t orden[4];
    preparar_orden(orden, SFUD_CMD_PAGE_PROGRAM, direccion);
    return habilitar_escritura() && transferencia(orden, sizeof(orden), datos, NULL, longitud);
}
