//
// Gestures.h
// Brenden Zounes
// 12/3/2026
//

#ifndef GESTURES_H
#define GESTURES_H

#include "driver/i2c_master.h"
#include "driver/i2c_slave.h"
#include "mpu6050.h"


// I2C Configuration
#define I2C_MASTER_SCL_IO 22      /*!< gpio number for I2C master clock */
#define I2C_MASTER_SDA_IO 21      /*!< gpio number for I2C master data  */
#define I2C_MASTER_NUM I2C_NUM_0  /*!< I2C port number for master dev */
#define I2C_MASTER_FREQ_HZ 100000 /*!< I2C master clock frequency */
#define I2C_MASTER_TX_BUF_DISABLE   0 /*!< I2C master doesn't need buffer */
#define I2C_MASTER_RX_BUF_DISABLE   0 /*!< I2C master doesn't need buffer */
#define I2C_MASTER_TIMEOUT_MS       1000

// Gesture constants / tunning
#define GRAV_LP_ALPHA 0.9
#define TWIST_THR 1.1
#define TILT_THR 5
#define MIN_RUN_TWIST 1
#define MIN_RUN_TILT 1

#define US_TO_S(x) ((x)/1000000.0)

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
void i2c_master_init(i2c_master_bus_handle_t *bus_handle);
void i2c_dev_init(i2c_master_bus_handle_t *bus_handle, i2c_master_dev_handle_t *dev_handle, uint16_t addr);
void i2c_sensor_mpu6050_init(i2c_master_dev_handle_t *dev_handle, mpu6050_handle_t *mpu, uint16_t addr);
void ChangeRotationPosition(float *axis, float delta);
uint8_t ProcessMpuFrame(mpu6050_acce_value_t const *acce, mpu6050_gyro_value_t const *gyro, g_vector_t *gvec, rot_ang_t *rot, int64_t dt);

#endif