/*
 * imu.h
 *
 *  Created on: Dec 12, 2026
 *      Author: sammy
 */

#ifndef CORE_INC_IMU_H_
#define CORE_INC_IMU_H_
#include <stdint.h>
#include "stm32h5xx_hal.h"


/*
 * ImuRawMeasurements will store the unconverted measurements received from the IMU's output registers.
 * Each measurement has three signed 16 bit integers which represents the X, Y, and Z axis.  [X, Y, Z]
 * Each sensor channel has an update flag since sensors produce measurements at different rates.
 */
typedef struct
{
	int16_t low_g_acceleration[3];
	int16_t high_g_acceleration[3];
	int16_t angular_velocity[3];

	uint8_t low_g_updated;
	uint8_t high_g_updated;
	uint8_t gyroscope_updated;

} ImuRawMeasurements;

/*
 * ImuMeasurements will store the converted IMU measurements.
 * Low-g and High-g acceleration is in meters per second squared.
 * Angular velocity is in radians per second.
 */
typedef struct {

	float low_g_acceleration_mps2[3];
	float high_g_acceleration_mps2[3];
	float angular_velocity_rad_per_s[3];

	uint8_t low_g_updated;
	uint8_t high_g_updated;
	uint8_t gyroscope_updated;

} ImuMeasurements;
#ifdef __cplusplus
extern "C" {
#endif

int32_t imu_check_identity(SPI_HandleTypeDef* spi_handle);
int32_t imu_initialize(SPI_HandleTypeDef* spi_handle);
int32_t imu_read_measurements(SPI_HandleTypeDef* spi_handle, ImuRawMeasurements* measurements);
int32_t convert_imu_measurements(const ImuRawMeasurements* measurements, ImuMeasurements* converted);
int32_t create_imu_samples(const ImuRawMeasurements* raw, const ImuMeasurements* converted, uint64_t timestamp_us);
#ifdef __cplusplus

}

#endif

#endif /* CORE_INC_IMU_H_ */

