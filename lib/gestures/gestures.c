//
// gestures.c
// Brenden Zounes
// 12/3/2026
//
#include "gestures.h"
#include <math.h>
#include "esp_log.h"
#include "esp_timer.h"
#define TAG "GESTURE ENGINE"

static const mpu6050_acce_fs_t ACC_SENS = ACCE_FS_8G;
static const mpu6050_gyro_fs_t GYRO_SENS = GYRO_FS_2000DPS;
static const mpu6050_filter_t MPU_FILT = MPU6050_FILTER_2;

esp_err_t i2c_master_init(i2c_master_bus_handle_t *bus_handle)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_MASTER_NUM,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    return i2c_new_master_bus(&bus_config, bus_handle);
}

esp_err_t i2c_dev_init(i2c_master_bus_handle_t *bus_handle, i2c_master_dev_handle_t *dev_handle, uint16_t addr)
{

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };

    return i2c_master_bus_add_device(*bus_handle, &dev_config, dev_handle);
}

esp_err_t i2c_sensor_mpu6050_config(mpu6050_handle_t mpu)
{
    esp_err_t ret; 
    // verify that the sensitivities were properly set - noticed a bug where
    // the configuration would be succesful but the sensitivities would not be
    // properly set.
    bool sens_set = false;
    float acce, gyro;
    ret = mpu6050_wake_up(mpu);
    if (ESP_OK != ret) {
        ESP_LOGE(TAG, "Failed to wake MPU6050: %s", esp_err_to_name(ret));
    }
    for (uint8_t t = 0; t < 3; t++)
    { 
        ret = mpu6050_config(mpu, ACC_SENS, GYRO_SENS);
        if (ESP_OK != ret) 
        {
            ESP_LOGE(TAG, "Failed to configure MPU6050: %s", esp_err_to_name(ret));
            return ret;
        }  
        ret = mpu6050_get_acce_sensitivity(mpu, &acce);
        if (ESP_OK != ret) 
        {
            ESP_LOGE(TAG, "Failed to retrive acce sensitivity: %s", esp_err_to_name(ret));
            return ret;
        } 
        ret = mpu6050_get_gyro_sensitivity(mpu, &gyro);
        if (ESP_OK != ret) 
        {
            ESP_LOGE(TAG, "Failed to retrive gyro sensitivity: %s", esp_err_to_name(ret));
            return ret;
        }
        ESP_LOGI(TAG,"ACCE: %.2f GYRO: %.2f", acce, gyro);
        if (verify_acce_sense(acce, ACC_SENS) && verify_gyro_sense(gyro, GYRO_SENS))
        {
            sens_set = true;
            break;
        }
        else
        {
            ESP_LOGI(TAG, "Sensitivity was not set properly...retrying");
        }
    }
    if (!sens_set)
    {
        ESP_LOGE(TAG, "Sensitivity was not properly set:");
        return ESP_FAIL;        
    }
    else
    {
        ESP_LOGI(TAG, "Sensitivities Validated: Acce: %.2f Gyro: %.2f", acce, gyro);
    }
    ret = mpu6050_config_filter(mpu, MPU_FILT);
    if (ESP_OK != ret) 
    {
        ESP_LOGE(TAG, "Failed to configure MPU6050 filter: %s", esp_err_to_name(ret));
        return ret;
    }
    return ret; 

}

bool verify_acce_sense(float acce, const mpu6050_acce_fs_t exp)
{
    // decode expected value
    float acce_expected;
    switch (exp)
    {
        case ACCE_FS_2G:
        acce_expected = 16384;
        break;

    case ACCE_FS_4G:
        acce_expected = 8192;
        break;

    case ACCE_FS_8G:
        acce_expected = 4096;
        break;

    case ACCE_FS_16G:
        acce_expected = 2048;
        break;

    default:
        acce_expected = -1.0;
        break;
    }
    return acce == acce_expected;
}

bool verify_gyro_sense(float gyro, const mpu6050_gyro_fs_t exp)
{
    //decode expected value
    float gyro_expected;
    switch (exp)
    {
    case GYRO_FS_250DPS:
        gyro_expected = 131;
        break;

    case GYRO_FS_500DPS:
        gyro_expected = 65.5;
        break;

    case GYRO_FS_1000DPS:
        gyro_expected = 32.8;
        break;

    case GYRO_FS_2000DPS:
        gyro_expected = 16.4;
        break;

    default:
        gyro_expected = -1.0;
        break;   
    }
    return gyro == gyro_expected;
}

