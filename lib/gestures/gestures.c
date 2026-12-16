//
// gestures.c
// Brenden Zounes
// 12/3/2026
//
#include "gestures.h"
#include <math.h>
#include "esp_log.h"
#include "esp_timer.h"
#define TAG "GESTURES"

void i2c_master_init(i2c_master_bus_handle_t *bus_handle)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_MASTER_NUM,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_new_master_bus(&bus_config, bus_handle);
}

void i2c_dev_init(i2c_master_bus_handle_t *bus_handle, i2c_master_dev_handle_t *dev_handle, uint16_t addr)
{

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };

    i2c_master_bus_add_device(*bus_handle, &dev_config, dev_handle);
}

void i2c_sensor_mpu6050_init(i2c_master_dev_handle_t *dev_handle, mpu6050_handle_t *mpu, uint16_t addr)
{
    esp_err_t ret;
    ESP_LOGI(TAG,"Initialing Device at address: %x", addr);
    *mpu = mpu6050_create(dev_handle, addr);

    ret = mpu6050_wake_up(*mpu);
    
    ret = mpu6050_config(*mpu, ACCE_FS_8G, GYRO_FS_2000DPS);

    
}

void ChangeRotationPosition(float *axis, float delta)
{
    //ESP_LOGI(TAG,"Current Axis: %f , Delta: %f", *axis, delta);
    *axis += delta;
    if (*axis > 360.0f)
    {
        *axis -= 360.0f;
    }
    else if (*axis < 0.0f)
    {
        *axis += 360.0f;
    }
}

uint8_t ProcessMpuFrame(mpu6050_acce_value_t const *acce, mpu6050_gyro_value_t const *gyro, g_vector_t *gvec, rot_ang_t *rot, int64_t dt)
{

    // returns bitmask: 0x01 twist, 0x02 tilt, 0x04 flip-over
    float fax = acce->acce_x, fay = acce->acce_y, faz = acce->acce_z;
    float wx = gyro->gyro_x, wy = gyro->gyro_y, wz = gyro->gyro_z;

    float amag = sqrtf(fax * fax + fay * fay + faz * faz);
    if (amag < 0.95f || amag > 1.05f)
        return 0x00; // accel not trustworthy as gravity right now
    
    float ghx = fax / amag, ghy = fay / amag, ghz = faz / amag; // gravity unit vector

    // smooth gravity vector
    gvec->gsx = GRAV_LP_ALPHA * gvec->gsx + (1 - GRAV_LP_ALPHA) * ghx;
    gvec->gsy = GRAV_LP_ALPHA * gvec->gsy + (1 - GRAV_LP_ALPHA) * ghy;
    gvec->gsz = GRAV_LP_ALPHA * gvec->gsz + (1 - GRAV_LP_ALPHA) * ghz;
    // --- twist: signed rotation about gravity ---
    float twistRate = wx * gvec->gsx + wy * gvec->gsy + wz * gvec->gsz; // deg/s

    uint8_t dStat = 0x00;

    if (fabsf(twistRate) > TWIST_THR)
    {
        rot->grun++;
        if (rot->grun >= MIN_RUN_TWIST)
        {
            rot->gmag = twistRate * US_TO_S(dt);
            ChangeRotationPosition(&rot->gangle, rot->gmag); // signed -> tracks CW/CCW
            dStat |= 0x01;
        }
    }
    else
    {
        rot->grun = 0;
    }
    return dStat;
}

