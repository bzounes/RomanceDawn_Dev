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
    // wake up first, some sensors ignore settings while asleep
    esp_err_t ret = mpu6050_wake_up(mpu);
    if (ESP_OK != ret) {
        ESP_LOGE(TAG, "Failed to wake MPU6050: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = mpu6050_config(mpu, ACCE_FS_8G, GYRO_FS_2000DPS);
    if (ESP_OK != ret) 
    {
        ESP_LOGE(TAG, "Failed to configure MPU6050: %s", esp_err_to_name(ret));
        return ret;
    } 
    ret = mpu6050_config_filter(mpu, MPU6050_FILTER_2);
    if (ESP_OK != ret) 
    {
        ESP_LOGE(TAG, "Failed to configure MPU6050 filter: %s", esp_err_to_name(ret));
        return ret;
    }
    // The sensor can accept the writes and still stay at its +/- 2 g, 250 dps defaults
    // when it has just powered up. Read the ranges back so the caller tries again
    float acce_sens, gyro_sens;
    ret = mpu6050_get_acce_sensitivity(mpu, &acce_sens);
    if (ESP_OK == ret)
    {
        ret = mpu6050_get_gyro_sensitivity(mpu, &gyro_sens);
    }
    if (ESP_OK == ret && (acce_sens != 4096.0f || gyro_sens != 16.4f))
    {
        ESP_LOGE(TAG, "MPU6050 did not keep its settings: %.0f LSB/g, %.1f LSB/dps", acce_sens, gyro_sens);
        ret = ESP_ERR_INVALID_STATE;
    }
    return ret;
}


void i2c_sensor_mpu6050_init(i2c_master_dev_handle_t *dev_handle, mpu6050_handle_t *mpu, uint16_t addr)
{
    esp_err_t ret;
    ESP_LOGI(TAG,"Initialing Device at address: %x", addr);
    *mpu = mpu6050_create(dev_handle, addr);

    ret = mpu6050_config(*mpu, ACCE_FS_8G, GYRO_FS_2000DPS);
    if (ESP_OK != ret) {
        ESP_LOGE(TAG, "Failed to configure MPU6050");
        return;
    }

    ret = mpu6050_config_filter(*mpu, MPU6050_FILTER_2);
    if (ESP_OK != ret) {
        ESP_LOGE(TAG, "Failed to configure MPU6050 filter");
        return;
    }

    ret = mpu6050_wake_up(*mpu);
}
