#!/bin/bash

# Build script for native C++ Android binary

set -e
# Configuration
ANDROID_ABI=${ANDROID_ABI:-arm64-v8a}
ANDROID_PLATFORM=${ANDROID_PLATFORM:-android-21}
BUILD_TYPE=${BUILD_TYPE:-Release}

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

echo "Building native C++ binary for Android..."
echo "NDK Path: $NDK_PATH"
echo "ABI: $ANDROID_ABI"
echo "Platform: $ANDROID_PLATFORM"
echo "Build Type: $BUILD_TYPE"

# Create build directory
BUILD_DIR="build-android-${ANDROID_ABI}"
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

echo "Build completed successfully!"
echo "Binary location: $BUILD_DIR/imu_recorder"