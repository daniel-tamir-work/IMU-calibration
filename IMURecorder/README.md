# Native C++ Android Binary

A minimal native C++ "Hello World" binary that runs directly on Android devices via command line.

## Prerequisites

1. **Android NDK**: Download and install from [Android Developer website](https://developer.android.com/ndk/downloads)
2. **Android SDK Platform Tools**: For `adb` command (usually comes with Android Studio)
3. **CMake**: Version 3.18.1 or higher
4. **Connected Android Device**: With USB debugging enabled

## Setup

1. Set the Android NDK environment variable:
   ```bash
   export ANDROID_NDK_ROOT=/path/to/your/android-ndk
   # OR
   export ANDROID_NDK=/path/to/your/android-ndk
   ```

2. Make sure `adb` is in your PATH:
   ```bash
   adb devices  # Should list your connected devices
   ```

## Building

Build the native binary for Android:

```bash
./build.sh
```

Optional environment variables:
- `ANDROID_ABI`: Target architecture (default: `arm64-v8a`)
  - Options: `arm64-v8a`, `armeabi-v7a`, `x86`, `x86_64`
- `ANDROID_PLATFORM`: Minimum Android API level (default: `android-21`)
- `BUILD_TYPE`: Build configuration (default: `Release`)

Example with custom settings:
```bash
ANDROID_ABI=armeabi-v7a ANDROID_PLATFORM=android-23 ./build.sh
```

## Deploying

Deploy the binary to a connected Android device:

```bash
# Deploy to default device
./deploy.sh

# Deploy to specific device
./deploy.sh DEVICE_ID
```

To find your device ID:
```bash
adb devices
```

## Running

Execute the binary on the Android device:

```bash
# Run on default device
./run.sh

# Run on specific device
./run.sh DEVICE_ID
```

## Quick Start

### Option 1: One-Command Workflow (Recommended)
```bash
# Build, deploy, and run in one command (uses default device: 2d411ae8)
./build_deploy_run.sh

# Or specify a different device
./build_deploy_run.sh YOUR_DEVICE_ID
```

### Option 2: Step-by-Step Workflow
```bash
# 1. Build the binary
./build.sh

# 2. Deploy to device
./deploy.sh YOUR_DEVICE_ID

# 3. Run on device
./run.sh YOUR_DEVICE_ID
```

## File Structure

```
.
├── src/
│   └── main.cpp           # C++ source code
├── CMakeLists.txt         # CMake build configuration
├── build.sh              # Build script
├── deploy.sh              # Deploy script
├── run.sh                 # Run script
├── build_deploy_run.sh    # Combined build, deploy & run script
└── README.md              # This file
```

## Output

The binary will print:
- Hello world message
- System information (OS, architecture, kernel)
- Process ID
- Success confirmation

## Troubleshooting

1. **"ANDROID_NDK_ROOT not set"**: Make sure to export the NDK path
2. **"adb not found"**: Install Android SDK platform-tools and add to PATH
3. **"Device not connected"**: Enable USB debugging and authorize the computer
4. **"Permission denied"**: The binary might not have execute permissions on device

## Architecture Support

The default build targets `arm64-v8a` (64-bit ARM) which works on most modern Android devices. For older devices, use:

```bash
ANDROID_ABI=armeabi-v7a ./build.sh
``` 