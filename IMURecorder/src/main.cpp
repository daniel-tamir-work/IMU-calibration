#include "imu.h"
#include <iostream>
#include <unistd.h>
#include <android/log.h>
#include <cstdlib>

#define LOG_TAG "IMURecorder"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)

int main() {
    std::cout << "Starting IMU Recorder..." << std::endl;

    imu sensor;
    
    sensor.register_gyro_callback([](const imu::ImuData& data) {
        std::cout << "gyro," << data.timestamp << "," << data.x << "," << data.y << "," << data.z << std::endl;
    });
    
    sensor.register_accel_callback([](const imu::ImuData& data) {
        std::cout << "accel," << data.timestamp << "," << data.x << "," << data.y << "," << data.z << std::endl;
    });
    
    sensor.start();

    // Block until the IMU worker stops. If it stopped due to an error, exit non-zero.
    sensor.wait();
    if (sensor.has_error()) {
        std::cerr << "IMURecorder fatal error: " << sensor.error_message() << std::endl;
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
