#!/bin/bash

# Deploy script for native C++ Android binary

set -e

# Configuration
DEVICE_ID=${1:-}
ANDROID_ABI=${ANDROID_ABI:-arm64-v8a}
TARGET_PATH="/data/local/tmp/imu_recorder"
BUILD_DIR="build-android-${ANDROID_ABI}"
BINARY_PATH="$BUILD_DIR/imu_recorder"

# Function to show usage
show_usage() {
    echo "Usage: $0 [DEVICE_ID]"
    echo ""
    echo "Deploy native C++ binary to Android device"
    echo ""
    echo "Arguments:"
    echo "  DEVICE_ID    Optional device ID (if not provided, uses default device)"
    echo ""
    echo "Examples:"
    echo "  $0                    # Deploy to default device"
    echo "  $0 emulator-5554     # Deploy to specific emulator"
    echo "  $0 ABC123DEF456      # Deploy to specific device"
    echo ""
    echo "To list connected devices: adb devices"
}

# Check if help is requested
if [ "$1" = "-h" ] || [ "$1" = "--help" ]; then
    show_usage
    exit 0
fi

# Check if adb is available
if ! command -v adb &> /dev/null; then
    echo "Error: adb not found in PATH"
    echo "Please install Android SDK platform-tools"
    exit 1
fi

# Check if binary exists
if [ ! -f "$BINARY_PATH" ]; then
    echo "Error: Binary not found at $BINARY_PATH"
    echo "Please run build.sh first"
    exit 1
fi

# Set device parameter
ADB_DEVICE=""
if [ -n "$DEVICE_ID" ]; then
    ADB_DEVICE="-s $DEVICE_ID"
    echo "Deploying to device: $DEVICE_ID"
else
    echo "Deploying to default device"
fi

# Check if device is connected
echo "Checking device connection..."
if ! adb $ADB_DEVICE shell echo "Device connected" > /dev/null 2>&1; then
    echo "Error: Device not connected or not responding"
    echo "Connected devices:"
    adb devices
    exit 1
fi

echo "Pushing binary to device..."
adb $ADB_DEVICE push "$BINARY_PATH" "$TARGET_PATH"

echo "Setting executable permissions..."
adb $ADB_DEVICE shell chmod +x "$TARGET_PATH"

echo "Deploy completed successfully!"
echo "Binary deployed to: $TARGET_PATH"
echo "To run: ./run.sh $DEVICE_ID" 