#!/bin/bash

# Run script for native C++ Android binary

set -e

# Configuration
DEVICE_ID=${1:-}
TARGET_PATH="/data/local/tmp/imu_recorder"

# Function to show usage
show_usage() {
    echo "Usage: $0 [DEVICE_ID]"
    echo ""
    echo "Run native C++ binary on Android device"
    echo ""
    echo "Arguments:"
    echo "  DEVICE_ID    Optional device ID (if not provided, uses default device)"
    echo ""
    echo "Examples:"
    echo "  $0                    # Run on default device"
    echo "  $0 emulator-5554     # Run on specific emulator"
    echo "  $0 ABC123DEF456      # Run on specific device"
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

# Set device parameter
ADB_DEVICE=""
if [ -n "$DEVICE_ID" ]; then
    ADB_DEVICE="-s $DEVICE_ID"
    echo "Running on device: $DEVICE_ID"
else
    echo "Running on default device"
fi

# Check if device is connected
echo "Checking device connection..."
if ! adb $ADB_DEVICE shell echo "Device connected" > /dev/null 2>&1; then
    echo "Error: Device not connected or not responding"
    echo "Connected devices:"
    adb devices
    exit 1
fi

# Check if binary exists on device
if ! adb $ADB_DEVICE shell test -f "$TARGET_PATH" > /dev/null 2>&1; then
    echo "Error: Binary not found on device at $TARGET_PATH"
    echo "Please run deploy.sh first"
    exit 1
fi

echo "Executing native binary on device..."
echo "----------------------------------------"
adb $ADB_DEVICE shell "$TARGET_PATH"
echo "----------------------------------------"
echo "Execution completed!" 