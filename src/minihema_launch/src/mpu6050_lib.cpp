// MPU6050 Accelerometer and Gyroscope C++ library
// Adapted from https://github.com/alex-mous/MPU6050-C-CPP-Library-for-Raspberry-Pi
// Copyright (c) 2019, Alex Mous
// Licensed under the CC BY-NC SA 4.0

#include "minihema_launch/mpu6050_lib.h"

#include <algorithm>
#include <cmath>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

extern "C" {
#include <i2c/smbus.h>
}

namespace
{
constexpr std::chrono::milliseconds kUpdatePeriod{10};
constexpr std::chrono::milliseconds kMaxSampleAge{100};
constexpr std::chrono::milliseconds kMaxUnchangedFrameAge{150};
constexpr std::chrono::milliseconds kReconnectDelay{500};
constexpr std::chrono::milliseconds kWakeDelay{50};
constexpr std::array<int, 3> kAccelOffsets{A_OFF_X, A_OFF_Y, A_OFF_Z};
constexpr std::array<int, 3> kGyroOffsets{G_OFF_X, G_OFF_Y, G_OFF_Z};

int decodeWord(const uint8_t * bytes)
{
	const int word = (static_cast<int>(bytes[0]) << 8) | bytes[1];
	return word < 0x8000 ? word : word - 0x10000;
}
} // namespace

MPU6050::MPU6050(uint8_t address, bool run_update_thread, bool calc_yaw)
	: address_(address), calc_yaw_(calc_yaw)
{
	if (run_update_thread) {
		running_ = true;
		worker_ = std::thread(&MPU6050::update, this);
	} else {
		connect();
	}
}

MPU6050::~MPU6050()
{
	running_ = false;
	if (worker_.joinable()) {
		worker_.join();
	}
	disconnect();
}

bool MPU6050::connect()
{
	fd_ = open("/dev/i2c-1", O_RDWR | O_CLOEXEC);
	if (fd_ < 0) {
		return false;
	}

	// Keep factory trim intact. Calibration offsets are applied in software.
	if (ioctl(fd_, I2C_SLAVE, static_cast<unsigned long>(address_)) < 0 ||
		i2c_smbus_read_byte_data(fd_, 0x75) != 0x68 || // WHO_AM_I
		i2c_smbus_write_byte_data(fd_, 0x6b, 0x00) != 0 || // wake
		i2c_smbus_write_byte_data(fd_, 0x1a, 0x03) != 0 || // DLPF 44 Hz
		i2c_smbus_write_byte_data(fd_, 0x19, 0x04) != 0 || // sample at 200 Hz
		i2c_smbus_write_byte_data(fd_, 0x1b, GYRO_CONFIG) != 0 ||
		i2c_smbus_write_byte_data(fd_, 0x1c, ACCEL_CONFIG) != 0)
	{
		disconnect();
		return false;
	}
	std::this_thread::sleep_for(kWakeDelay);
	// A reset can leave the I2C address responding while the sensor is back in sleep mode.
	if (i2c_smbus_read_byte_data(fd_, 0x6b) != 0x00 ||
		i2c_smbus_read_byte_data(fd_, 0x19) != 0x04)
	{
		disconnect();
		return false;
	}
	return true;
}

void MPU6050::disconnect()
{
	if (fd_ >= 0) {
		close(fd_);
		fd_ = -1;
	}
}

bool MPU6050::readRaw(Sample & raw)
{
	uint8_t start_register = 0x3b; // ACCEL_XOUT_H
	uint8_t frame[14]; // accel XYZ, temperature, gyro XYZ
	i2c_msg messages[] = {
		{address_, 0, 1, &start_register},
		{address_, I2C_M_RD, sizeof(frame), frame}
	};
	i2c_rdwr_ioctl_data transfer{messages, 2};
	if (ioctl(fd_, I2C_RDWR, &transfer) != 2) {
		return false;
	}
	if ((frame[0] == 0x00 || frame[0] == 0xff) &&
		std::all_of(frame + 1, frame + sizeof(frame), [&](uint8_t byte) { return byte == frame[0]; }))
	{
		return false;
	}
	for (std::size_t axis = 0; axis < 3; ++axis) {
		raw.accel[axis] = decodeWord(&frame[2 * axis]);
		raw.gyro[axis] = decodeWord(&frame[8 + 2 * axis]);
	}
	return true;
}

bool MPU6050::getOffsets(Sample & offsets)
{
	// The offset tool owns the bus synchronously.
	if (worker_.joinable() || (fd_ < 0 && !connect())) {
		return false;
	}
	constexpr int sample_count = 10000;
	Sample totals;
	for (int i = 0; i < sample_count; ++i) {
		Sample raw;
		if (!readRaw(raw)) {
			disconnect();
			return false;
		}
		for (std::size_t axis = 0; axis < 3; ++axis) {
			totals.accel[axis] += raw.accel[axis];
			totals.gyro[axis] += raw.gyro[axis];
		}
	}
	for (std::size_t axis = 0; axis < 3; ++axis) {
		offsets.accel[axis] = totals.accel[axis] / sample_count;
		offsets.gyro[axis] = totals.gyro[axis] / sample_count;
	}
	offsets.accel[2] -= ACCEL_SENS;
	return true;
}

Quaternion MPU6050::getQuat(const std::array<float, 3> & angles)
{
	const double cr = std::cos(angles[0] * 0.5);
	const double sr = std::sin(angles[0] * 0.5);
	const double cp = std::cos(angles[1] * 0.5);
	const double sp = std::sin(angles[1] * 0.5);
	const double cy = std::cos(angles[2] * 0.5);
	const double sy = std::sin(angles[2] * 0.5);
	return {
		cr * cp * cy + sr * sp * sy,
		sr * cp * cy - cr * sp * sy,
		cr * sp * cy + sr * cp * sy,
		cr * cp * sy - sr * sp * cy
	};
}

bool MPU6050::getLatestSample(Sample & sample)
{
	std::lock_guard<std::mutex> lock(data_mutex_);
	if (!valid_ || Clock::now() - latest_time_ > kMaxSampleAge) {
		return false;
	}
	sample = latest_;
	return true;
}

void MPU6050::update()
{
	std::array<float, 3> filter_angles{}; // degrees
	Clock::time_point previous_time{};
	Clock::time_point raw_changed_at{};
	Sample previous_raw;
	bool have_raw = false;
	bool have_previous = false;

	while (running_) {
		const bool connected = fd_ >= 0 || connect();
		const auto sample_time = Clock::now();
		Sample sample;
		const bool valid_frame = connected && readRaw(sample);
		if (valid_frame && (!have_raw || sample.accel != previous_raw.accel ||
			sample.gyro != previous_raw.gyro))
		{
			previous_raw = sample;
			raw_changed_at = sample_time;
			have_raw = true;
		}
		if (!valid_frame || sample_time - raw_changed_at > kMaxUnchangedFrameAge) {
			{
				std::lock_guard<std::mutex> lock(data_mutex_);
				valid_ = false;
			}
			have_previous = false;
			disconnect();
			std::this_thread::sleep_for(kReconnectDelay);
			continue;
		}

		for (std::size_t axis = 0; axis < 3; ++axis) {
			const double accel_g = std::round((sample.accel[axis] - kAccelOffsets[axis]) *
				1000.0 / ACCEL_SENS) / 1000.0;
			const double gyro_deg = std::round((sample.gyro[axis] - kGyroOffsets[axis]) *
				1000.0 / GYRO_SENS) / 1000.0;
			sample.accel[axis] = accel_g * M_PER_SECS_SQUARED;
			sample.gyro[axis] = gyro_deg / RAD_T_DEG;
		}

		const auto elapsed = sample_time - previous_time;
		if (have_previous && elapsed > kMaxSampleAge) {
			have_previous = false;
		}
		const float dt = have_previous ? std::chrono::duration<float>(elapsed).count() : 0;
		const float accel_sum = std::abs(sample.accel[0]) + std::abs(sample.accel[1]) +
			std::abs(sample.accel[2]);
		const float gyro_sum = std::abs(sample.gyro[0]) + std::abs(sample.gyro[1]) +
			std::abs(sample.gyro[2]);

		for (std::size_t axis = 0; axis < 2; ++axis) {
			const float accel_angle = std::atan2(sample.accel[2], sample.accel[1 - axis]) *
				RAD_T_DEG - 90.0;
			float gyro_angle = have_previous ?
				filter_angles[axis] + sample.gyro[axis] * dt : accel_angle;
			if (std::abs(gyro_angle - accel_angle) > 5) {
				gyro_angle = accel_angle;
			}
			if (gyro_sum <= 0.3) {
				filter_angles[axis] = accel_angle;
			} else if (accel_sum > 0.1 && accel_sum < 3) {
				filter_angles[axis] = (1 - TAU) * gyro_angle + TAU * accel_angle;
			} else {
				filter_angles[axis] = gyro_angle;
			}
		}
		filter_angles[2] = calc_yaw_ && have_previous ?
			filter_angles[2] + sample.gyro[2] * dt : 0;
		for (std::size_t axis = 0; axis < 3; ++axis) {
			sample.angles[axis] = filter_angles[axis] / RAD_T_DEG;
		}

		{
			std::lock_guard<std::mutex> lock(data_mutex_);
			latest_ = sample;
			latest_time_ = sample_time;
			valid_ = true;
		}
		previous_time = sample_time;
		have_previous = true;
		std::this_thread::sleep_until(sample_time + kUpdatePeriod);
	}
}
