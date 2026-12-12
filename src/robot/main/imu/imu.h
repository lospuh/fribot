
#ifndef IMU_H
#define IMU_H

#include "esp_err.h"
#include "mpu6050.h"
#include <driver/i2c_master.h>
#include "packet.h"

typedef struct {
	i2c_master_bus_handle_t i2c_bus_handle;
	i2c_master_dev_handle_t i2c_dev_handle;
	float accel_sens;
	float gyro_sens;
	bool enabled;
} imu_handle_t;

typedef struct {
	uint16_t address;
	uint32_t clock_speed;
	accel_ranges_e accel_range;
	gyro_ranges_e gyro_range;
	bool auto_wakeup;
} imu_config_t;


typedef struct {
	vec3f_t accel;
	vec3f_t gyro;

	bool recv_gyro;
	bool recv_accel;
} imu_raw_data_t;

typedef struct {

	vec3f_t accel;
	vec3f_t gyro;

	// TODO:
	// filtered data's values

} imu_physical_t;

/* PUBLIC */
esp_err_t imu_init(imu_handle_t *dev, const imu_config_t config);
imu_config_t imu_default_config();
esp_err_t imu_wakeup(imu_handle_t *dev);
esp_err_t imu_whoami_check(imu_handle_t *dev);
esp_err_t imu_read(imu_handle_t *dev, const uint8_t addr, uint8_t *buf, const uint8_t size);
esp_err_t imu_write(imu_handle_t *dev, const uint8_t addr, const uint8_t *buf, const uint8_t size);
esp_err_t imu_read_raw_data(imu_handle_t *dev, imu_raw_data_t *data);
bool imu_to_physical(const imu_handle_t *dev, const imu_raw_data_t *raw, imu_physical_t *out);


/* PRIVATE */
esp_err_t imu_configure(imu_handle_t *dev, const imu_config_t config);
esp_err_t i2c_init(i2c_master_bus_handle_t *handle, uint8_t scl_num, uint8_t sda_num);

float get_accel_sensitivity(accel_ranges_e range);
float get_gyro_sensitivity(gyro_ranges_e range);

#endif
