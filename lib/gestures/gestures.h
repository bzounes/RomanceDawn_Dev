//
// Gestures.h
// Brenden Zounes
// 12/3/2026
// Main gesture engine. Responsible for initalizing the sensor and reporting
// what gesture has been detected. Maintains an internal state machine of 
// device position and gravity.

#ifndef GESTURES_H
#define GESTURES_H

#include "driver/i2c_master.h"
#include "driver/i2c_slave.h"
#include "mpu6050.h"


// I2C Configuration
#define I2C_MASTER_SCL_IO 21      /*!< gpio number for I2C master clock */
#define I2C_MASTER_SDA_IO 22      /*!< gpio number for I2C master data  */
#define I2C_MASTER_NUM I2C_NUM_0  /*!< I2C port number for master dev */
#define I2C_MASTER_FREQ_HZ 100000 /*!< I2C master clock frequency */
#define I2C_MASTER_TX_BUF_DISABLE   0 /*!< I2C master doesn't need buffer */
#define I2C_MASTER_RX_BUF_DISABLE   0 /*!< I2C master doesn't need buffer */
#define I2C_MASTER_TIMEOUT_MS       50

// datatypes
typedef struct 
{
    float gsx;
    float gsy;
    float gsz;
} g_vector_t;

typedef struct
{
    float fangle;
    uint8_t frun;
    float fmag;
    float gangle;
    uint8_t grun;
    float gmag;
    g_vector_t lastAcc;
} rot_ang_t;

//prototypes
esp_err_t i2c_master_init(i2c_master_bus_handle_t *bus_handle);
esp_err_t i2c_dev_init(i2c_master_bus_handle_t *bus_handle, i2c_master_dev_handle_t *dev_handle, uint16_t addr);
esp_err_t i2c_sensor_mpu6050_config(mpu6050_handle_t mpu);
bool verify_acce_sense(float acce, const mpu6050_acce_fs_t exp);
bool verify_gyro_sense(float gyro, const mpu6050_gyro_fs_t exp);

#endif