#pragma once

#include <functional>
#include <thread>
#include <atomic>
#include <string>
#include <mutex>
#include <android/sensor.h>
#include <android/looper.h>

class imu {
public:
    struct ImuData {
        long long timestamp;
        float x;
        float y;
        float z;
    };

    using ImuCallback = std::function<void(const ImuData&)>;

    imu();
    ~imu();

    void register_gyro_callback(ImuCallback callback);
    void register_accel_callback(ImuCallback callback);
    void start();
    void stop();
    void wait();

    bool has_error() const { return error_flag.load(); }
    std::string error_message() const;

private:
    ASensorManager* sensorManager;
    const ASensor* gyroSensor;
    const ASensor* accelSensor;
    ASensorEventQueue* sensorEventQueue;
    ALooper* looper;

    ImuCallback gyroCallback;
    ImuCallback accelCallback;

    std::atomic<bool> running;
    std::thread workerThread;
    std::atomic<bool> error_flag{false};
    mutable std::mutex error_mutex;
    std::string error_msg;

    void workerLoop();
    static int onSensorEvent(int fd, int events, void* data);
    void set_error(const char* msg);
};

