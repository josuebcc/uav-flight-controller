/**
 * @file icm-42688.c
 * @brief ICM-42688 6-axis IMU sensor driver implementation
 * @author Yusuf Karaböcek
 * @date July 2025
 */

#include "icm-42688.h"
#include "stm32f4xx_hal.h"

#define RESET_DONE_MASK           0x10U
#define DATA_READY_MASK           0x08U
#define REGISTER_STARTUP_MS       2U
#define ID_PROBE_ATTEMPTS         5U
#define ID_PROBE_INTERVAL_MS      5U
#define SENSOR_STARTUP_MS         50U
#define SENSOR_STARTUP_TIMEOUT_MS 100U
#define READY_POLL_MS             5U
/* INT1 configuration, as in Betaflight's ICM-426xx driver. */
#define INT1_PULSED_PP_HIGH       0x03U  /* INT_CONFIG: pulsed, push-pull, active high */
#define INT_ASYNC_RESET_MASK      0x10U  /* INT_CONFIG1: must be cleared for INT1 to work */
#define UI_DRDY_INT1_EN           0x08U  /* INT_SOURCE0: data ready on INT1 */
/* Sensitivities at the reset full-scale ranges (±16 g, ±2000 dps). */
#define ACCEL_LSB_PER_G           2048.0f
#define GYRO_LSB_PER_DPS          16.4f

/**
 * @brief Write single register
 * @param dev Pointer to sensor context
 * @param reg Register address
 * @param value Value to write
 * @return 0 on success, negative value on error
 */
static int write_register(icm42688_t *dev, uint8_t reg, uint8_t value) {
    return dev->bus.write(reg, &value, 1);
}

/**
 * @brief Read single register
 * @param dev Pointer to sensor context
 * @param reg Register address
 * @param value Pointer to store read value
 * @return 0 on success, negative value on error
 */
static int read_register(icm42688_t *dev, uint8_t reg, uint8_t *value) {
    return dev->bus.read(reg, value, 1);
}

static int detect_device(icm42688_t *dev)
{
    for (unsigned int attempt = 0; attempt < ID_PROBE_ATTEMPTS; ++attempt) {
        uint8_t id;
        const int result = read_register(dev, WHO_AM_I_REG, &id);
        if (result == 0) {
            dev->who_am_i = id;
            dev->id_read_result = result;
            if (id == ICM42688_DEVICE_ID) {
                return ICM42688_OK;
            }
        } else if (dev->id_read_result != 0) {
            dev->id_read_result = result;
        }
        if (attempt + 1U < ID_PROBE_ATTEMPTS) {
            HAL_Delay(ID_PROBE_INTERVAL_MS);
        }
    }
    return dev->id_read_result == 0 ? ICM42688_ERR_ID : ICM42688_ERR_READ;
}

int icm42688_init(icm42688_t *dev) {
    if (!dev) {
        return ICM42688_ERR_ARG;
    }
    dev->who_am_i = 0;
    dev->id_read_result = ICM42688_ERR_ARG;
    if (!dev->bus.read || !dev->bus.write) {
        return ICM42688_ERR_ARG;
    }

    uint8_t status = 0;

    /* Also cover the >=1 ms register-access startup time after power-on. */
    HAL_Delay(REGISTER_STARTUP_MS);

    const int probe_result = detect_device(dev);
    if (probe_result != ICM42688_OK) {
        return probe_result;
    }

    /* Reset device */
    if (write_register(dev, ICM42688_REG_DEVICE_CONFIG, 0x01) != 0) {
        return ICM42688_ERR_RESET;
    }
    /* DS-000347: no register access for at least 1 ms after soft reset. */
    HAL_Delay(REGISTER_STARTUP_MS);
    if (read_register(dev, ICM42688_REG_INT_STATUS, &status) != 0) {
        return ICM42688_ERR_READ;
    }
    if ((status & RESET_DONE_MASK) == 0U) {
        return ICM42688_ERR_RESET;
    }

    /* Power management: enable accelerometer and gyroscope */
    if (write_register(dev, ICM42688_PWR_MGMT0, 0x0F) != 0) {
        return ICM42688_ERR_POWER;
    }

    /* Gyro startup is typically 30 ms; also keep it ON for at least 45 ms.
     * No register writes are issued during the initial 200 us mode transition.
     * Check actual data availability instead of assuming the delay is enough.
     */
    HAL_Delay(SENSOR_STARTUP_MS);
    for (uint32_t waited_ms = SENSOR_STARTUP_MS; ; waited_ms += READY_POLL_MS) {
        if (read_register(dev, ICM42688_REG_INT_STATUS, &status) != 0) {
            return ICM42688_ERR_READ;
        }
        if ((status & DATA_READY_MASK) != 0U) {
            return ICM42688_OK;
        }
        if (waited_ms >= SENSOR_STARTUP_TIMEOUT_MS) {
            return ICM42688_ERR_READY_TIMEOUT;
        }
        HAL_Delay(READY_POLL_MS);
    }
}

int icm42688_enable_data_ready_int(icm42688_t *dev) {
    if (!dev || !dev->bus.read || !dev->bus.write) {
        return ICM42688_ERR_ARG;
    }
    if (write_register(dev, ICM42688_REG_INT_CONFIG, INT1_PULSED_PP_HIGH) != 0) {
        return ICM42688_ERR_WRITE;
    }
    uint8_t config1;
    if (read_register(dev, ICM42688_REG_INT_CONFIG1, &config1) != 0) {
        return ICM42688_ERR_READ;
    }
    if (write_register(dev, ICM42688_REG_INT_CONFIG1, (uint8_t)(config1 & ~INT_ASYNC_RESET_MASK)) != 0) {
        return ICM42688_ERR_WRITE;
    }
    /* Route only the data-ready event to INT1 (replaces the reset-done default). */
    if (write_register(dev, ICM42688_REG_INT_SOURCE0, UI_DRDY_INT1_EN) != 0) {
        return ICM42688_ERR_WRITE;
    }
    return ICM42688_OK;
}

int icm42688_data_ready(icm42688_t *dev, bool *ready) {
    if (!dev || !dev->bus.read || !ready) {
        return ICM42688_ERR_ARG;
    }
    uint8_t status;
    if (read_register(dev, ICM42688_REG_INT_STATUS, &status) != 0) {
        return ICM42688_ERR_READ;
    }
    *ready = (status & DATA_READY_MASK) != 0U;
    return ICM42688_OK;
}

int icm42688_read_temp(icm42688_t *dev, int16_t *temp) {
    if(!dev || !dev->bus.read || !temp) return ICM42688_ERR_ARG;

    uint8_t buf[2];
    if(dev->bus.read(ICM42688_REG_TEMP_DATA1, buf, 2) != 0) return -2;
    
    *temp = (int16_t)((buf[0] << 8) | buf[1]);
    return 0;
}

int icm42688_read_accel(icm42688_t *dev, int16_t *accel_x, int16_t *accel_y, int16_t *accel_z) {
    if(!dev || !dev->bus.read || !accel_x || !accel_y || !accel_z) return ICM42688_ERR_ARG;

    uint8_t buf[6];
    if(dev->bus.read(ICM42688_REG_ACCEL_DATA_X1, buf, 6) != 0) return -2;

    *accel_x = (int16_t)((buf[0] << 8) | buf[1]);
    *accel_y = (int16_t)((buf[2] << 8) | buf[3]);
    *accel_z = (int16_t)((buf[4] << 8) | buf[5]);
    return 0;
}

int icm42688_read_gyro(icm42688_t *dev, int16_t *gyro_x, int16_t *gyro_y, int16_t *gyro_z) {
    if(!dev || !dev->bus.read || !gyro_x || !gyro_y || !gyro_z) return ICM42688_ERR_ARG;

    uint8_t buf[6];
    if(dev->bus.read(ICM42688_REG_GYRO_DATA_X1, buf, 6) != 0) return -2;

    *gyro_x = (int16_t)((buf[0] << 8) | buf[1]);
    *gyro_y = (int16_t)((buf[2] << 8) | buf[3]);
    *gyro_z = (int16_t)((buf[4] << 8) | buf[5]);
    return 0;
}

int icm42688_read_all(icm42688_t *dev, icm42688_data_t *data) {
    if(!dev || !dev->bus.read || !data) return ICM42688_ERR_ARG;

    uint8_t buf[14];
    
    if(dev->bus.read(ICM42688_REG_TEMP_DATA1, buf, 14) != 0) return -2;

    data->temp = (int16_t)((buf[0] << 8) | buf[1]);

    data->accel_x = (int16_t)((buf[2] << 8) | buf[3]);
    data->accel_y = (int16_t)((buf[4] << 8) | buf[5]);
    data->accel_z = (int16_t)((buf[6] << 8) | buf[7]);

    data->gyro_x = (int16_t)((buf[8] << 8) | buf[9]);
    data->gyro_y = (int16_t)((buf[10] << 8) | buf[11]);
    data->gyro_z = (int16_t)((buf[12] << 8) | buf[13]);

    return 0;
}

int icm42688_read_scaled(icm42688_t *dev, icm42688_scaled_t *data) {
    if (!data) return ICM42688_ERR_ARG;

    icm42688_data_t raw;
    const int result = icm42688_read_all(dev, &raw);
    if (result != ICM42688_OK) return result;

    data->accel_g[0] = raw.accel_x / ACCEL_LSB_PER_G;
    data->accel_g[1] = raw.accel_y / ACCEL_LSB_PER_G;
    data->accel_g[2] = raw.accel_z / ACCEL_LSB_PER_G;

    data->gyro_dps[0] = raw.gyro_x / GYRO_LSB_PER_DPS;
    data->gyro_dps[1] = raw.gyro_y / GYRO_LSB_PER_DPS;
    data->gyro_dps[2] = raw.gyro_z / GYRO_LSB_PER_DPS;

    return ICM42688_OK;
}
