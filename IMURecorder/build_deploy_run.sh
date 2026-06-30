#!/bin/bash

# Combined build, deploy, and run script for native C++ Android binary

set -e
# export ANDROID_NDK_ROOT=/home/dor/Projects/android-ndk-r27d/

# Configuration
DEFAULT_DEVICE_ID="c4d59cd1"
DEVICE_ID=${1:-$DEFAULT_DEVICE_ID}
ANDROID_ABI=${ANDROID_ABI:-arm64-v8a}
ANDROID_PLATFORM=${ANDROID_PLATFORM:-android-21}
BUILD_TYPE=${BUILD_TYPE:-Release}
TARGET_PATH="/data/local/tmp/imu_recorder"
BUILD_DIR="build-android-${ANDROID_ABI}"
BINARY_PATH="$BUILD_DIR/imu_recorder"

# Function to show usage
show_usage() {
    echo "Usage: $0 [DEVICE_ID]"
    echo ""
    echo "Build, deploy, and run native C++ binary on Android device"
    echo ""
    echo "Arguments:"
    echo "  DEVICE_ID    Optional device ID (default: $DEFAULT_DEVICE_ID)"
    echo ""
    echo "Examples:"
    echo "  $0                    # Use default device ($DEFAULT_DEVICE_ID)"
    echo "  $0 emulator-5554     # Use specific emulator"
    echo "  $0 ABC123DEF456      # Use specific device"
    echo ""
    echo "Environment variables:"
    echo "  ANDROID_ABI      Target architecture (default: arm64-v8a)"
    echo "  ANDROID_PLATFORM Android API level (default: android-21)"
    echo "  BUILD_TYPE       Build configuration (default: Release)"
    echo ""
    echo "To list connected devices: adb devices"
}

# Check if help is requested
if [ "$1" = "-h" ] || [ "$1" = "--help" ]; then
    show_usage
    exit 0
fi

echo "========================================"
echo "Native C++ Android Build, Deploy & Run"
echo "========================================"
echo "Device ID: $DEVICE_ID"
echo "ABI: $ANDROID_ABI"
echo "Platform: $ANDROID_PLATFORM"
echo "Build Type: $BUILD_TYPE"
echo ""

# Step 1: BUILD
echo "🔨 STEP 1: Building..."
echo "----------------------------------------"

# Check if Android NDK is available
if [ -z "$ANDROID_NDK_ROOT" ] && [ -z "$ANDROID_NDK" ]; then
    echo "Error: ANDROID_NDK_ROOT or ANDROID_NDK environment variable not set"
    echo "Please set it to your Android NDK installation path"
    echo "Example: export ANDROID_NDK_ROOT=/path/to/android-ndk"
    exit 1
fi

# Use ANDROID_NDK_ROOT or fallback to ANDROID_NDK
NDK_PATH=${ANDROID_NDK_ROOT:-$ANDROID_NDK}

if [ ! -d "$NDK_PATH" ]; then
    echo "Error: Android NDK not found at $NDK_PATH"
    exit 1
fi

echo "NDK Path: $NDK_PATH"

# Create build directory
mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"

# Configure with CMake
cmake .. \
    -DCMAKE_TOOLCHAIN_FILE="$NDK_PATH/build/cmake/android.toolchain.cmake" \
    -DANDROID_ABI="$ANDROID_ABI" \
    -DANDROID_PLATFORM="$ANDROID_PLATFORM" \
    -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
    -DANDROID_STL=c++_static

# Build
cmake --build . --parallel $(nproc)

echo "✅ Build completed successfully!"
echo "Binary location: $BINARY_PATH"
echo ""

# Go back to project root
cd ..

# Step 2: DEPLOY
echo "📱 STEP 2: Deploying..."
echo "----------------------------------------"

# Check if adb is available
if ! command -v adb &> /dev/null; then
    echo "Error: adb not found in PATH"
    echo "Please install Android SDK platform-tools"
    exit 1
fi

# Check if binary exists
if [ ! -f "$BINARY_PATH" ]; then
    echo "Error: Binary not found at $BINARY_PATH"
    echo "Build may have failed"
    exit 1
fi

echo "Deploying to device: $DEVICE_ID"

# Set device parameter
ADB_DEVICE="-s $DEVICE_ID"

# Check if device is connected
echo "Checking device connection..."
if ! adb $ADB_DEVICE shell echo "Device connected" > /dev/null 2>&1; then
    echo "Error: Device $DEVICE_ID not connected or not responding"
    echo "Connected devices:"
    adb devices
    exit 1
fi

echo "Pushing binary to device..."
adb $ADB_DEVICE push "$BINARY_PATH" "$TARGET_PATH"

echo "Setting executable permissions..."
adb $ADB_DEVICE shell chmod +x "$TARGET_PATH"

echo "✅ Deploy completed successfully!"
echo "Binary deployed to: $TARGET_PATH"
echo ""

# Step 3: RUN
echo "🚀 STEP 3: Running..."
echo "----------------------------------------"

# Check if binary exists on device
if ! adb $ADB_DEVICE shell test -f "$TARGET_PATH" > /dev/null 2>&1; then
    echo "Error: Binary not found on device at $TARGET_PATH"
    echo "Deploy may have failed"
    exit 1
fi

echo "Executing native binary on device $DEVICE_ID..."
echo "========================================"
adb $ADB_DEVICE shell "$TARGET_PATH"
echo "========================================"
echo "✅ Execution completed successfully!"
echo ""
echo "🎉 All steps completed! Binary is running on device $DEVICE_ID" 
