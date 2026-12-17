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

#ifdef __cplusplus
extern "C" {
#endif

int32_t imu_check_identity(SPI_HandleTypeDef* spi_handle);

#ifdef __cplusplus

}

#endif

#endif /* CORE_INC_IMU_H_ */

