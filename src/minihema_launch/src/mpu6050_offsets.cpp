// MPU6050 offsets program

// Adapted from Example.cpp at https://github.com/alex-mous/MPU6050-C-CPP-Library-for-Raspberry-Pi

#include "minihema_launch/mpu6050_lib.h"

#include <iostream>

int main() {
	MPU6050 device(0x68, false);
	MPU6050::Sample offsets;

	std::this_thread::sleep_for(std::chrono::seconds(1));

	// Calculate the offsets
	std::cout << "\nPlease keep the MPU6050 module level and still. This may take a few minutes.\n\n";
	std::cout << "Calculating offsets ...\n\n";
	if (!device.getOffsets(offsets)) {
		std::cerr << "MPU6050 I2C read failed. No offsets calculated.\n";
		return 1;
	}
	std::cout << "Gyroscope offsets:\n";
	std::cout << "------------------\n";
	std::cout << "X: " << offsets.gyro[0] << "\n";
	std::cout << "Y: " << offsets.gyro[1] << "\n";
	std::cout << "Z: " << offsets.gyro[2] << "\n\n";

	std::cout << "Accelerometer offsets:\n";
	std::cout << "----------------------\n";
	std::cout << "X: " << offsets.accel[0] << "\n";
	std::cout << "Y: " << offsets.accel[1] << "\n";
	std::cout << "Z: " << offsets.accel[2] << "\n\n";

	std::cout << "Include the obtained offsets in the respective macros of the mpu6050_lib.h file.\n";
	
	return 0;
}

