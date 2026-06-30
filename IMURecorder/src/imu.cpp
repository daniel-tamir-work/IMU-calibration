#include "imu.h"
#include <iostream>
#include <android/log.h>
#include <unistd.h>
#include <cstdio>

#define LOG_TAG "IMURecorder"
#define LOGE(...) do { \
    __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__); \
    std::fprintf(stderr, __VA_ARGS__); \
    std::fprintf(stderr, "\n"); \
    std::fflush(stderr); \
} while (0)
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)

imu::imu() : sensorManager(nullptr), gyroSensor(nullptr), accelSensor(nullptr), 
             sensorEventQueue(nullptr), looper(nullptr), running(false) {
    sensorManager = ASensorManager_getInstance();
}

imu::~imu() {
    stop();
}

void imu::register_gyro_callback(ImuCallback callback) {
    gyroCallback = callback;
}

void imu::register_accel_callback(ImuCallback callback) {
    accelCallback = callback;
}

void imu::start() {
    if (running) return;
    error_flag = false;
    {
        std::lock_guard<std::mutex> lock(error_mutex);
        error_msg.clear();
    }
    running = true;
    workerThread = std::thread(&imu::workerLoop, this);
}

void imu::stop() {
    if (!running) return;
    running = false;
    if (workerThread.joinable()) {
        workerThread.join();
    }
}

void imu::wait() {
    if (workerThread.joinable()) {
        workerThread.join();
    }
}

std::string imu::error_message() const {
    std::lock_guard<std::mutex> lock(error_mutex);
    return error_msg;
}

void imu::set_error(const char* msg) {
    error_flag = true;
    {
        std::lock_guard<std::mutex> lock(error_mutex);
        error_msg = msg ? msg : "Unknown IMU error";
    }
    // Also log immediately (now goes to stderr + logcat)
    LOGE("%s", error_msg.c_str());
}

void imu::workerLoop() {
    // Ensure clean state for (re)starts
    gyroSensor = nullptr;
    accelSensor = nullptr;
    sensorEventQueue = nullptr;
    looper = nullptr;

    looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS);
    if (!looper) {
        set_error("Failed to prepare looper");
        running = false;
        return;
    }

    sensorEventQueue = ASensorManager_createEventQueue(sensorManager, looper, 1, onSensorEvent, this);
    if (!sensorEventQueue) {
        set_error("Failed to create sensor event queue");
        running = false;
        return;
    }
    
    if(false) {
        // LOGE("Test Error!");
        set_error("Test Error!");
        running = false;
        return;
    }

    // Get sensors
    gyroSensor = ASensorManager_getDefaultSensor(sensorManager, ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED);
    if (!gyroSensor) {
        LOGI("Uncalibrated gyroscope not found, trying default gyroscope");
        gyroSensor = ASensorManager_getDefaultSensor(sensorManager, ASENSOR_TYPE_GYROSCOPE);
        if (!gyroSensor) {
            set_error("Default gyroscope not found");
            running = false;
            return;
        }
    }

    accelSensor = ASensorManager_getDefaultSensor(sensorManager, ASENSOR_TYPE_ACCELEROMETER_UNCALIBRATED);
    if (!accelSensor) {
        LOGI("Uncalibrated accelerometer not found, trying default accelerometer");
        accelSensor = ASensorManager_getDefaultSensor(sensorManager, ASENSOR_TYPE_ACCELEROMETER);
        if (!accelSensor) {
            set_error("Default accelerometer not found");
            running = false;
            return;
        }
    }

    // Enable sensors
    if (gyroSensor) {
        if (ASensorEventQueue_enableSensor(sensorEventQueue, gyroSensor) < 0) {
            set_error("Failed to enable gyroscope");
        } else {
            ASensorEventQueue_setEventRate(sensorEventQueue, gyroSensor, 5000); // 200Hz (5000 microseconds)
        }
    }

    if (accelSensor) {
        if (ASensorEventQueue_enableSensor(sensorEventQueue, accelSensor) < 0) {
            set_error("Failed to enable accelerometer");
        } else {
            ASensorEventQueue_setEventRate(sensorEventQueue, accelSensor, 5000); // 200Hz (5000 microseconds)
        }
    }

    while (running) {
        int ident = ALooper_pollOnce(100, nullptr, nullptr, nullptr);
        // pollOnce returns ALOOPER_POLL_TIMEOUT (0) or ALOOPER_POLL_ERROR (-1) or ident
    }

    // Cleanup
    if (gyroSensor) ASensorEventQueue_disableSensor(sensorEventQueue, gyroSensor);
    if (accelSensor) ASensorEventQueue_disableSensor(sensorEventQueue, accelSensor);
    if (sensorEventQueue) {
        ASensorManager_destroyEventQueue(sensorManager, sensorEventQueue);
        sensorEventQueue = nullptr;
    }
}

int imu::onSensorEvent(int fd, int events, void* data) {
    imu* self = static_cast<imu*>(data);
    ASensorEvent event;
    while (ASensorEventQueue_getEvents(self->sensorEventQueue, &event, 1) > 0) {
        ImuData imuData;
        imuData.timestamp = event.timestamp;
        
        if (event.type == ASENSOR_TYPE_GYROSCOPE_UNCALIBRATED) {
            imuData.x = event.uncalibrated_gyro.x_uncalib;
            imuData.y = event.uncalibrated_gyro.y_uncalib;
            imuData.z = event.uncalibrated_gyro.z_uncalib;
            if (self->gyroCallback) self->gyroCallback(imuData);
            
        } else if (event.type == ASENSOR_TYPE_GYROSCOPE) {
            imuData.x = event.gyro.x;
            imuData.y = event.gyro.y;
            imuData.z = event.gyro.z;
            if (self->gyroCallback) self->gyroCallback(imuData);
        } else if (event.type == ASENSOR_TYPE_ACCELEROMETER_UNCALIBRATED) {
            imuData.x = event.uncalibrated_acceleration.x_uncalib;
            imuData.y = event.uncalibrated_acceleration.y_uncalib;
            imuData.z = event.uncalibrated_acceleration.z_uncalib;
            if (self->accelCallback) self->accelCallback(imuData);

        } else if (event.type == ASENSOR_TYPE_ACCELEROMETER) {
            imuData.x = event.acceleration.x;
            imuData.y = event.acceleration.y;
            imuData.z = event.acceleration.z;
            if (self->accelCallback) self->accelCallback(imuData);
        }
    }
    return 1;
}

