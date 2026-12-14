// MPU6050 covariance program
// Currently only variances are considered for the imu covariance arrays

#include "minihema_launch/mpu6050_lib.h"

#include <iostream>

// Function to find mean
float mean(float array[], int n) {
    float sum = 0.0f;

    for (int i = 0; i < n; i++)
        sum += array[i];
    return sum / n;
}

// Function to find variance
float variance(float array[], int n) {
    float sum = 0.0f;

    float array_mean = mean(array, n); 

    for (int i = 0; i < n; i++)
        sum += (array[i] - array_mean) * (array[i] - array_mean);
    return sum / (n - 1);
}

int main() {

    // Initialize variables and arrays
    MPU6050 device(0x68, true, true);
    constexpr int sample_size = 500;        // Sample data size to calculate variance on
    float orient_var[3];                    // Orientation variances
    float ang_vel_var[3];                   // Angular velocity variances 
    float lin_accel_var[3];                 // Linear acceleration variances
    float roll_array[sample_size];          // Array of roll values
    float pitch_array[sample_size];         // Array of pitch values
    float yaw_array[sample_size];           // Array of yaw values
    float ang_vel_x_array[sample_size];     // Array of angular velocity values in x-axis
    float ang_vel_y_array[sample_size];     // Array of angular velocity values in y-axis
    float ang_vel_z_array[sample_size];     // Array of angular velocity values in z-axis
    float lin_accel_x_array[sample_size];   // Array of linear acceleration values in x-axis 
    float lin_accel_y_array[sample_size];   // Array of linear acceleration values in y-axis
    float lin_accel_z_array[sample_size];   // Array of linear acceleration values in z-axis

    std::this_thread::sleep_for(std::chrono::seconds(1));

    std::cout << "\nPlease keep the MPU6050 module level and still. \n";
    std::cout << "Reading and appending " << sample_size << " sensor data points to respective arrays" << ", it may take a while ... \n\n";

    // Read and append sensor data to arrays
    for (int i = 0; i < sample_size; i++) {
        MPU6050::Sample sample;
        if (!device.getLatestSample(sample)) {
            std::cerr << "MPU6050 I2C sample unavailable. No variances calculated.\n";
            return 1;
        }
        roll_array[i] = sample.angles[0];
        pitch_array[i] = sample.angles[1];
        yaw_array[i] = sample.angles[2];
        ang_vel_x_array[i] = sample.gyro[0];
        ang_vel_y_array[i] = sample.gyro[1];
        ang_vel_z_array[i] = sample.gyro[2];
        lin_accel_x_array[i] = sample.accel[0];
        lin_accel_y_array[i] = sample.accel[1];
        lin_accel_z_array[i] = sample.accel[2];

        std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }

    std::cout << "Calculating variances ...\n\n";

    // Calculate variances
    orient_var[0] = variance(roll_array, sample_size);
    orient_var[1] = variance(pitch_array, sample_size);
    orient_var[2] = variance(yaw_array, sample_size);
    ang_vel_var[0] = variance(ang_vel_x_array, sample_size);
    ang_vel_var[1] = variance(ang_vel_y_array, sample_size);
    ang_vel_var[2] = variance(ang_vel_z_array, sample_size);
    lin_accel_var[0] = variance(lin_accel_x_array, sample_size);
    lin_accel_var[1] = variance(lin_accel_y_array, sample_size);
    lin_accel_var[2] = variance(lin_accel_z_array, sample_size);

    // Output variance	
    std::cout << "static_covariance_orientation: [" << orient_var[0] << ", 0.0, 0.0, "
            << orient_var[1] << ", 0.0, 0.0, " << orient_var[2] << ", 0.0, 0.0]\n";
    std::cout << "static_covariance_angular_velocity: [" << ang_vel_var[0] << ", 0.0, 0.0, " 
            << ang_vel_var[1] << ", 0.0, 0.0, " << ang_vel_var[2] << ", 0.0, 0.0]\n";
    std::cout << "static_covariance_linear_acceleration: [" << lin_accel_var[0] << ", 0.0, 0.0, " 
            << lin_accel_var[1] << ", 0.0, 0.0, " << lin_accel_var[2] << ", 0.0, 0.0]\n\n";

    std::cout << "Paste covariance arrays in the imu_broadcaster ros__parameters section in minihema_launch/config/controllers.yaml.\n";

    return 0;
}
