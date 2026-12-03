# ICM-42688 Driver for STM32 (I2C & SPI)

A small C driver library for the ICM-42688 6-axis IMU sensor, adapted here to STM32F4 HAL.
Register access uses **I2C** or **SPI** read/write callbacks. Initialization uses
`HAL_Delay()` directly; the bus structure still contains only `read` and `write`.

---

## Features

- ✅ Read temperature, accelerometer, and gyroscope data  
- ✅ Supports both I2C and SPI via function pointer abstraction  
- ✅ Simple API with separate functions for temperature, accel, gyro, and combined read  
- ✅ Easily extendable and portable to different MCUs  
- ✅ Professional documentation with Doxygen support
- ✅ Live debugging support with global variables

---

## File Structure

```
icm-42688-p-driver/
├── inc/                    # Header files (.h)
│   ├── icm-42688.h        # Main sensor API
│   ├── i2c_driver.h       # I2C communication interface
│   └── spi_driver.h       # SPI communication interface
├── src/                    # Source files (.c)
│   ├── icm-42688.c        # Main sensor implementation
│   ├── i2c_driver.c       # I2C driver implementation
│   └── spi_driver.c       # SPI driver implementation
├── example/                # Example application
│   └── main.c             # Complete usage example
└── README.md              # This file
```

---

## Quick Start

### 1. Include Headers
```c
#include "icm-42688.h"
#include "i2c_driver.h"    // For I2C communication
// OR
#include "spi_driver.h"    // For SPI communication
```

### 2. Initialize Sensor
```c
icm42688_t imu_sensor;

// For I2C
i2c_driver_init_i2c1(0x68 << 1);  // Initialize I2C1 with device address
imu_sensor.bus.read = i2c_read_wrapper;
imu_sensor.bus.write = i2c_write_wrapper;

// For SPI
imu_sensor.bus.read = spi_read_wrapper;
imu_sensor.bus.write = spi_write_wrapper;

// Initialize sensor
int result = icm42688_init(&imu_sensor);
if (result == 0) {
    // Initialization successful
}
```

### 3. Read Sensor Data
```c
icm42688_data_t sensor_data;

// Read all data at once
if (icm42688_read_all(&imu_sensor, &sensor_data) == 0) {
    // Access data:
    int16_t temp = sensor_data.temp;
    int16_t accel_x = sensor_data.accel_x;
    int16_t accel_y = sensor_data.accel_y;
    int16_t accel_z = sensor_data.accel_z;
    int16_t gyro_x = sensor_data.gyro_x;
    int16_t gyro_y = sensor_data.gyro_y;
    int16_t gyro_z = sensor_data.gyro_z;
}
```

---

## API Reference

### Data Structures

#### `icm42688_data_t`
```c
typedef struct {
    int16_t accel_x;    /**< Accelerometer X-axis data */
    int16_t accel_y;    /**< Accelerometer Y-axis data */
    int16_t accel_z;    /**< Accelerometer Z-axis data */
    int16_t gyro_x;     /**< Gyroscope X-axis data */
    int16_t gyro_y;     /**< Gyroscope Y-axis data */
    int16_t gyro_z;     /**< Gyroscope Z-axis data */
    int16_t temp;       /**< Temperature data */
} icm42688_data_t;
```

#### `icm42688_t`
```c
typedef struct {
    icm42688_bus_t bus; /**< Communication bus interface */
    uint8_t who_am_i;  /**< Last identification byte read during initialization */
    int id_read_result; /**< Bus result for the reported identification byte */
} icm42688_t;
```

### Core Functions

#### `icm42688_init(icm42688_t *dev)`
- **Purpose**: Initialize the ICM-42688 sensor
- **Parameters**: `dev` - Pointer to sensor context
- **Returns**: `0` on success, negative value on error
- **Error Codes**:
  - `-1`: Null device pointer or missing read/write callback
  - `-2`: Register read error (identification or status)
  - `-3`: Wrong device ID (expected 0x47)
  - `-4`: Power management error
  - `-5`: Reset write failed or RESET_DONE was not confirmed
  - `-6`: DATA_RDY did not appear during startup polling

Call this function from normal application context after HAL, SysTick and the bus
have been initialized. It waits 2 ms before the first register access and
tries WHO_AM_I up to five times at 5 ms intervals. Once it reads `0x47`, it
writes reset, waits 2 ms and verifies RESET_DONE in INT_STATUS.
It then enables the sensors, waits 50 ms and polls DATA_RDY every 5 ms, up to
100 ms of programmed waits after enable. Bus transaction time is additional.
Reading INT_STATUS clears its flags; initialization consumes these status flags.

The reset delay and status bits follow [TDK DS-000347, sections 14.1 and 14.21](https://product.tdk.cn/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf).
The 50 ms startup wait provides margin over the typical 30 ms gyro startup;
DATA_RDY is checked rather than treating that delay alone as proof of readiness.

#### `icm42688_read_all(icm42688_t *dev, icm42688_data_t *data)`
- **Purpose**: Read all sensor data (temperature, accelerometer, gyroscope)
- **Parameters**: 
  - `dev` - Pointer to sensor context
  - `data` - Pointer to data structure
- **Returns**: `0` on success, negative value on error

#### `icm42688_read_temp(icm42688_t *dev, int16_t *temp)`
- **Purpose**: Read temperature data only
- **Parameters**: 
  - `dev` - Pointer to sensor context
  - `temp` - Pointer to temperature value
- **Returns**: `0` on success, negative value on error

#### `icm42688_read_accel(icm42688_t *dev, int16_t *accel_x, int16_t *accel_y, int16_t *accel_z)`
- **Purpose**: Read accelerometer data only
- **Parameters**: 
  - `dev` - Pointer to sensor context
  - `accel_x, accel_y, accel_z` - Pointers to acceleration values
- **Returns**: `0` on success, negative value on error

#### `icm42688_read_gyro(icm42688_t *dev, int16_t *gyro_x, int16_t *gyro_y, int16_t *gyro_z)`
- **Purpose**: Read gyroscope data only
- **Parameters**: 
  - `dev` - Pointer to sensor context
  - `gyro_x, gyro_y, gyro_z` - Pointers to angular velocity values
- **Returns**: `0` on success, negative value on error

---

## Complete Example (main.c)

### I2C Example
```c
#include "main.h"
#include "icm-42688.h"
#include "i2c_driver.h"

/* Global variables for debugging */
icm42688_t imu_sensor;
icm42688_data_t sensor_data;
int debug_init_result = -1;
int debug_read_result = -1;

int main(void) {
    /* Initialize HAL and peripherals */
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    
    /* Initialize I2C driver */
    i2c_driver_init_i2c1(0x68 << 1);
    
    /* Configure sensor */
    imu_sensor.bus.read = i2c_read_wrapper;
    imu_sensor.bus.write = i2c_write_wrapper;
    
    /* Initialize sensor */
    debug_init_result = icm42688_init(&imu_sensor);
    
    while (1) {
        if (debug_init_result == 0) {
            debug_read_result = icm42688_read_all(&imu_sensor, &sensor_data);
            
            if (debug_read_result == 0) {
                /* Data is available in sensor_data structure */
                /* Use sensor_data.temp, sensor_data.accel_x, etc. */
            }
        }
        HAL_Delay(100);
    }
}
```

### SPI Example
```c
#include "main.h"
#include "icm-42688.h"
#include "spi_driver.h"

/* Global variables for debugging */
icm42688_t imu_sensor;
icm42688_data_t sensor_data;
int debug_init_result = -1;
int debug_read_result = -1;

int main(void) {
    /* Initialize HAL and peripherals */
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_SPI3_Init();
    
    /* Configure sensor for SPI */
    imu_sensor.bus.read = spi_read_wrapper;
    imu_sensor.bus.write = spi_write_wrapper;
    
    /* Initialize sensor */
    debug_init_result = icm42688_init(&imu_sensor);
    
    while (1) {
        if (debug_init_result == 0) {
            debug_read_result = icm42688_read_all(&imu_sensor, &sensor_data);
            
            if (debug_read_result == 0) {
                /* Data is available in sensor_data structure */
                /* Use sensor_data.temp, sensor_data.accel_x, etc. */
            }
        }
        HAL_Delay(100);
    }
}
```

---

## Hardware Connections

### I2C Connection
```
STM32          ICM-42688
I2C1_SDA  -->  SDA
I2C1_SCL  -->  SCL
3.3V      -->  VDD
GND       -->  GND
```

### SPI Connection
```
STM32          ICM-42688
PB5 (SPI3_MOSI) -->  SDI
PB4 (SPI3_MISO) <--  SDO
PB3 (SPI3_SCK)  -->  SCK
PA15            -->  CS (GYRO_CS, initially high)
3.3V      -->  VDD
GND       -->  GND
```

---

## Debugging with Live Expressions

Add these global variables to your main.c for real-time debugging:

```c
/* Debug variables for Live Expressions */
int16_t debug_accel_x = 0;
int16_t debug_accel_y = 0;
int16_t debug_accel_z = 0;
int16_t debug_gyro_x = 0;
int16_t debug_gyro_y = 0;
int16_t debug_gyro_z = 0;
int16_t debug_temp = 0;
int debug_init_result = -1;
int debug_read_result = -1;
```

Then update them in your main loop:
```c
if (debug_read_result == 0) {
    debug_accel_x = sensor_data.accel_x;
    debug_accel_y = sensor_data.accel_y;
    debug_accel_z = sensor_data.accel_z;
    debug_gyro_x = sensor_data.gyro_x;
    debug_gyro_y = sensor_data.gyro_y;
    debug_gyro_z = sensor_data.gyro_z;
    debug_temp = sensor_data.temp;
}
```

Add these variables to your IDE's Live Expressions window to monitor sensor data in real-time.

---

## Error Handling

### Common Error Codes
- `0`: Success
- `-1`: Null pointer or invalid parameters
- `-2`: Communication error (read/write failed)
- `-3`: Wrong device ID (check connections)
- `-4`: Configuration error
- `-5`: Reset failed or not confirmed
- `-6`: Startup data-ready timeout

### Troubleshooting
1. **Wrong device ID (-3)**: Check I2C/SPI connections and device address
2. **Communication errors (-2)**: Verify bus configuration and timing
3. **Null pointer (-1)**: Ensure all pointers are properly initialized

---

## Author

**Yusuf Karaböcek**  
Electrical and Electronics Engineering  
📧 yusufkarabocekz@gmail.com

---

## License

This project is provided as-is for educational and development purposes.
