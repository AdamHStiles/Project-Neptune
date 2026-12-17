/*
 * imu.cpp
 *
 *
 * Project Neptune IMU bench testing
 *
 * Hardware:
 * 	Microcontroller: NUCLEO-H533RE
 * 	IMU: STMicroelectronics LSM6DSV320X
 * 	Communication interface: SPI4
 * 	Chip select pin: PC9 active low
 *
 * Purpose:
 * 	The purpose of this file is to provide the functions required for the STM32 microcontroller to communicate with and configure the
 * 	LSM6DSV320X inertial measurement unit.
 * 	The IMU contains a low-g accelerometer, a high g accelerometer, and a gyroscope.
 *
 * References:
 * 	STMicroelectronics example implementation:
 *  https://github.com/STMicroelectronics/STMems_Standard_C_drivers/blob/master/lsm6dsv320x_STdC/examples/lsm6dsv320x_read_fifo.c
 *
 * STMicroelectronics IMU driver:
 * 	https://github.com/STMicroelectronics/lsm6dsv320x-pid
 *
 * LSM6DSV320X datasheet:
 * 	https://www.st.com/resource/en/datasheet/lsm6dsv320x.pdf
 *
 *
 *  Created on: Dec 11, 2026
 *      Author: sammy
 */




#include "main.h"
#include "imu.h"
#include "lsm6dsv320x_reg.h"

#include <cstdint>


namespace {

	/*
	 * The IMU uses the most significant bit of the SPI command byte to distinguish between read and write commands.
	 * In this case the most significant bit being 1 means we are sending a read command. The most significant bit being 0 means we are sending a write command.
	 * Commands are 1 byte long. Within the command byte we must specify the register address we are sending the command to, and the most significant bit.
	 *
	 * Example:
	 * If we are sending a read command to the register address 0x12 (00010010) we must mask it using a bitwise OR with 0x80 (10000000) to make the most significant bit 1.
	 * So the resulting byte would be 10010010
	 */

    constexpr std::uint8_t imu_spi_read_bit = 0x80U; // This specifies the read bit we use to mask our register address.
    constexpr std::uint32_t spi_timeout_ms = 10U; // This sets the maximum waiting time for each blocking HAL SPI operation, currently set to 10 milliseconds. This prevents the application from waiting indefinitely.

    /*
     * This function's purpose is to allow the IMU driver to read from one or more registers from the IMU using the STM32's SPI.
     *
     * parameters:
     * 	handle - This is a pointer to an automatically generated struct called hspi4 in main.c. This struct identifies the physical SPI (SPI4) and contains configuration information, whether SPI4 is ready, busy transmitting/receiving, and error information.
     * 	register_address - The address of the first register to read from the IMU (we can read multiple registers but only the first address is needed since we can auto increment to the next address for other data.)
     * 	data - pointer to where the received data from the IMU will be stored.
     * 	length - The number of bytes to read from the IMU.
     *
     * 	Return:
     * 	 0 - SPI communication success
     * 	 -1 - Invalid parameters or SPI communication failed.
     */
    std::int32_t imu_read_registers(void* handle, std::uint8_t register_address, std::uint8_t* data, std::uint16_t length) {

    	// If the parameters are null or empty return -1
    	if (handle == nullptr || data == nullptr || length == 0U ) {
    		return -1;
    	}

    	if (register_address > 0x7FU) {
    	   return -1;
    	}
    	/*
    	 * convert the handle from a void pointer back into a pointer to the SPI_HandleTypeDef structure
    	 */
    	SPI_HandleTypeDef* spi_handle = static_cast<SPI_HandleTypeDef*>(handle);

    	// Using the bitwise OR to set the most significant bit to 1, which indicates a read operation.
    	const std::uint8_t read_command = register_address | imu_spi_read_bit;
    	//Setting the IMU's PC9 pin to low to select the IMU for SPI communication.
    	HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
    	//Send the read command to the IMU over SPI4, then we store the result in the status variable.
    	HAL_StatusTypeDef status = HAL_SPI_Transmit(spi_handle, &read_command, 1U, spi_timeout_ms);
    	//If the read command transmitted successfully then we receive the requested number of bytes and store them at the data memory address. The result of the reception is stored in status.
    	if (status == HAL_OK) {
    		status = HAL_SPI_Receive(spi_handle, data, length, spi_timeout_ms);
    	}
    	// Setting the IMU's PC9 back to high to de-select the IMU for SPI communication.
    	HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
    	//If either the transmission or the reception failed then return -1 which tells the IMU driver that the operation failed.
    	if (status != HAL_OK) {
    		return -1;
    	}

    	return 0;
    }

    /*
     * This function allows the IMU driver to write data to one or more registers inside the IMU using the STM32 SPI.
     * Writing commands to the IMU will allow us to configure its settings like sampling frequency and measurement ranges.
     *
     * Parameters:
     * 	handle - Pointer to the STM32 SPI handle.
     * 	register_address - Address to the first register we want to write to.
     * 	data - pointer to the data we want to send to the IMU.
     * 	length - The number of bytes of data we want to transmit.
     *
     * 	Return:
     * 	 0 - SPI communication success
     * 	 -1 - Invalid parameters or SPI communication failed.
     */
    std::int32_t imu_write_registers(void* handle, std::uint8_t register_address, const std::uint8_t* data, std::uint16_t length
    ) {
    	if (handle == nullptr || data == nullptr || length == 0U ) {
    		return -1;
    	}

    	SPI_HandleTypeDef* spi_handle = static_cast<SPI_HandleTypeDef*>(handle);

    	// Reject addresses with the most significant bit set to 1.
    	if (register_address > 0x7FU) {
    		return -1;
    	}

    	const std::uint8_t write_command = register_address;

    	// Set the IMU's PC9 to low to select the IMU for SPI communication
    	HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);

    	//Transmit the write command to tell the IMU which register we will write to.
    	HAL_StatusTypeDef status = HAL_SPI_Transmit(spi_handle, &write_command, 1U, spi_timeout_ms);

    	// If the command transmitted successfully then transmit the data that will be stored in the IMU's registers.
    	if (status == HAL_OK) {
    		status = HAL_SPI_Transmit(spi_handle, data, length, spi_timeout_ms);
    	}

    	// De-select the IMU for SPI communication
    	HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

    	// If either the transmission or the reception failed then return -1 which tells the IMU driver that the operation failed.
    	if (status != HAL_OK) {
    		return -1;
    	}
    	return 0;
    }

    /*
     * This function creates a structure containing the information the IMU driver needs to communicate with the hardware.
     * Since the IMU driver is designed to work with different microcontrollers, it does not know how to utilize our microcontroller to talk to the IMU.
     * We have to provide the IMU driver with our own read and write functions, and a delay function that works with our specific microcontroller.
     * The read and write functions are defined above, meanwhile the delay function HAL_Delay comes directly from the STM32's HAL driver library.
     *
     * Parameters:
     *  spi_handle - A pointer to the STM32 SPI handle which is used to communicate with the IMU.
     *
     * Return:
     * 	imu_context - struct
     */
    stmdev_ctx_t create_imu_context(SPI_HandleTypeDef* spi_handle) {
    	// stmdev_ctx_t is a structure defined by the IMU driver in ThirdParty/lsm6dsv320x_reg.h line 126.
    	// The struct contains the fields: write_reg, read_reg, mdelay, and handle, which must be filled in.
    	stmdev_ctx_t imu_context{};

    	imu_context.read_reg = imu_read_registers;
    	imu_context.write_reg = imu_write_registers;
    	imu_context.mdelay = HAL_Delay;
    	imu_context.handle = spi_handle;

    	// Return the filled in stmdev_ctx_t structure.
    	return imu_context;
    }



}

/*
 * This function checks that the device communicating with the STM32 over SPI is the LSM6DSV320X IMU.
 * Since this function is called in main.c we use extern C, so that this function can be called by a C file.
 *
 * Parameters:
 *  spi_handle - A pointer to the STM32 SPI handle which is used to communicate with the IMU.
 *
 * Return:
 * 	0 - The device ID matches the expected ID.
 * 	-1 - Failed to read from the WHO_AM_I register.
 * 	-2 - The device ID does not match the expected ID.
 *
 */
extern "C" std::int32_t imu_check_identity(SPI_HandleTypeDef* spi_handle) {

	const stmdev_ctx_t imu_context = create_imu_context(spi_handle);

	std::uint8_t device_id = 0;

	// Call the IMU driver's device ID function to read from the WHO_AM_I register. The function stores the device id in device_id and returns the result of the operation in read_status.
	const std::int32_t read_status = lsm6dsv320x_device_id_get(&imu_context, &device_id);

	if (read_status != 0) {
		return -1;
	}

	if (device_id != LSM6DSV320X_ID) {
		return -2;
	}

	return 0;
}

/*
 * This function configures the LSM6DSV320X IMU using functions provided by the IMU driver.
 *
 * The initialization  steps are:
 *  1. Software reset to restore it to default settings.
 *  2. Enable Block data update
 *  3. Configure Low-g accelerometer range.
 *
 * Block Data Update is a feature which prevents us from combining two different measurements.
 * For example each accelerometer axis reading is 16 bits, however the IMU registers only hold 8 bits. So the measurement is split between two registers.
 * The first 8 bits of the reading is called the "low byte" (bits 7-0), and the second 8 bits is called the "High Byte" (bits 15-8).
 * We need to read both bytes together in order to get one measurement.
 * There could be a case where after reading the low byte and before reading the high byte, the IMU cycles to the next measurement. Meaning we would have the low byte of measurement one, and the high byte of measurement two.
 * To prevent this case, we enable Block Data Update which is a blocking mechanism where the IMU will not update the pair of registers we are reading from, until both low byte and high bytes of the previous measurements are read by our MCU, ensuring both low and high bytes are read together.
 *
 *  Parameters:
 *   spi_handle - A pointer to the STM32 SPI handle which is used to communicate with the IMU.
 *
 *  return:
 *   0 - all configuration operations were successful.
 *   -1 - software reset failed
 *   -2 - failed to enable block data update.
 *   -3 failed to configure low-g accelerometer range.
 *   -4 failed to configure high-g accelerometer range.
 *
 */
extern "C" std::int32_t imu_initialize(SPI_HandleTypeDef* spi_handle) {

	const stmdev_ctx_t imu_context = create_imu_context(spi_handle);

	// Perform a software reset to reset the IMU's control registers to default values.
	const std::int32_t reset_status = lsm6dsv320x_sw_reset(&imu_context);

	if (reset_status != 0 ) {
		return -1;
	}

	// Enables block data update, we pass in "PROPERTY_ENABLE" which is a macro defined in the IMU drivers header equivalent to 1U, indicating we are enabling this feature. PROPERTY_DISABLE (0U) would disable the feature.
	const std::int32_t bdu_status = lsm6dsv320x_block_data_update_set(&imu_context, PROPERTY_ENABLE);

	if (bdu_status!=0) {
		return -2;
	}

	// This configures the low-g accelerometer's range to plus or minus 2 g. LSM6DSV320X_2g is an enum constant defined by the IMU driver.
	const std::int32_t low_g_range_status = lsm6dsv320x_xl_full_scale_set(&imu_context, LSM6DSV320X_2g);

	if (low_g_range_status != 0) {
			return -3;
		}

	//  This configures the high-g accelerometers range to plus or minus 64 g
	const std::int32_t high_g_range_status = lsm6dsv320x_hg_xl_full_scale_set(&imu_context, LSM6DSV320X_64g);

	if (high_g_range_status != 0) {
		return -4;
	}
	return 0;
}


