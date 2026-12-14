//-------------------------------MPU6050 Accelerometer and Gyroscope C++ library-----------------------------
//Made changes to class and renamed file. Adapted from Alex Mous (https://github.com/alex-mous/MPU6050-C-CPP-Library-for-Raspberry-Pi)
//Copyright (c) 2019, Alex Mous
//Licensed under the CC BY-NC SA 4.0

#ifndef MINIHEMA_LAUNCH__MPU6050_LIB_H_
#define MINIHEMA_LAUNCH__MPU6050_LIB_H_

//-----------------------MODIFY THESE PARAMETERS-----------------------

#define GYRO_RANGE 0 //Select which gyroscope range to use (see the table below) - Default is 0
//	Gyroscope Range
//	0	+/- 250 degrees/second
//	1	+/- 500 degrees/second
//	2	+/- 1000 degrees/second
//	3	+/- 2000 degrees/second
//See the MPU6000 Register Map for more information


#define ACCEL_RANGE 0 //Select which accelerometer range to use (see the table below) - Default is 0
//	Accelerometer Range
//	0	+/- 2g
//	1	+/- 4g
//	2	+/- 8g
//	3	+/- 16g
//See the MPU6000 Register Map for more information


//Offsets - supply your own here (calculate offsets with getOffsets function)
//    Gyroscope
#define G_OFF_X -57
#define G_OFF_Y -370
#define G_OFF_Z 28

//     Accelerometer
#define A_OFF_X 236
#define A_OFF_Y -784
#define A_OFF_Z -331

//-----------------------END MODIFY THESE PARAMETERS-----------------------

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <thread>

#define TAU 0.05 //Complementary filter percentage
#define RAD_T_DEG 57.29577951308 //Radians to degrees (180/PI)
#define M_PER_SECS_SQUARED 9.80665 //Acceleration G-unit to m/s^2

//Select the appropriate settings
#if GYRO_RANGE == 1
	#define GYRO_SENS 65.5
	#define GYRO_CONFIG 0b00001000
#elif GYRO_RANGE == 2
	#define GYRO_SENS 32.8
	#define GYRO_CONFIG 0b00010000
#elif GYRO_RANGE == 3
	#define GYRO_SENS 16.4
	#define GYRO_CONFIG 0b00011000
#else //Otherwise, default to 0
	#define GYRO_SENS 131.0
	#define GYRO_CONFIG 0b00000000
#endif
#undef GYRO_RANGE


#if ACCEL_RANGE == 1
	#define ACCEL_SENS 8192.0
	#define ACCEL_CONFIG 0b00001000
#elif ACCEL_RANGE == 2
	#define ACCEL_SENS 4096.0
	#define ACCEL_CONFIG 0b00010000
#elif ACCEL_RANGE == 3
	#define ACCEL_SENS 2048.0
	#define ACCEL_CONFIG 0b00011000
#else //Otherwise, default to 0
	#define ACCEL_SENS 16384.0
	#define ACCEL_CONFIG 0b00000000
#endif
#undef ACCEL_RANGE

struct Quaternion
{
	double w, x, y, z;
};

class MPU6050
{
public:
	struct Sample
	{
		std::array<float, 3> accel{};  // m/s²
		std::array<float, 3> gyro{};   // rad/s
		std::array<float, 3> angles{}; // rad
	};

	explicit MPU6050(uint8_t address, bool run_update_thread = true, bool calc_yaw = false);
	~MPU6050();

	// Copies one fresh sample without performing I²C operations.
	bool getLatestSample(Sample & sample);
	bool getOffsets(Sample & offsets);
	static Quaternion getQuat(const std::array<float, 3> & angles);

private:
	using Clock = std::chrono::steady_clock;

	bool connect();
	void disconnect();
	bool readRaw(Sample & raw);
	void update();

	const uint8_t address_;
	const bool calc_yaw_;
	int fd_ = -1;
	std::atomic<bool> running_{false};
	std::thread worker_;
	std::mutex data_mutex_;
	Sample latest_{};
	Clock::time_point latest_time_{};
	bool valid_ = false;
};

#endif

