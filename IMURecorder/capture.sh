#!/bin/bash

# IMU Data Capture Script
# Usage: capture.sh [duration_in_seconds] [device_id]
# Example: capture.sh 10
# Example: capture.sh 30 43c81710

set -e

# Default values
DEFAULT_DURATION=10
DEFAULT_DEVICE_ID="bf9a4902"

# Parse arguments
DURATION=${1:-$DEFAULT_DURATION}
DEVICE_ID=${2:-$DEFAULT_DEVICE_ID}

# Function to show usage
show_usage() {
    echo "Usage: $0 [DURATION] [DEVICE_ID]"
    echo ""
    echo "Capture IMU data for specified duration"
    echo ""
    echo "Arguments:"
    echo "  DURATION     Duration in seconds (default: $DEFAULT_DURATION)"
    echo "  DEVICE_ID    Android device ID (default: $DEFAULT_DEVICE_ID)"
    echo ""
    echo "Examples:"
    echo "  $0                    # Record for 10 seconds on default device"
    echo "  $0 30                 # Record for 30 seconds on default device"
    echo "  $0 60 emulator-5554   # Record for 60 seconds on emulator"
    echo "  $0 120 ABC123DEF456   # Record for 120 seconds on specific device"
    echo ""
    echo "Output:"
    echo "  Data will be saved to: log.txt"
    echo "  Format: sensor_type,timestamp,x,y,z"
    echo ""
    echo "To list connected devices: adb devices"
}

# Check if help is requested
if [ "$1" = "-h" ] || [ "$1" = "--help" ]; then
    show_usage
    exit 0
fi

# Validate duration
if ! [[ "$DURATION" =~ ^[0-9]+$ ]] || [ "$DURATION" -le 0 ]; then
    echo "Error: Duration must be a positive integer"
    echo "Usage: $0 [DURATION] [DEVICE_ID]"
    exit 1
fi

echo "========================================"
echo "IMU Data Capture Script"
echo "========================================"
echo "Duration: $DURATION seconds"
echo "Device ID: $DEVICE_ID"
echo "Output file: log.txt"
echo ""

# Check if build_deploy_run.sh exists
if [ ! -f "./build_deploy_run.sh" ]; then
    echo "Error: build_deploy_run.sh not found in current directory"
    echo "Please run this script from the IMURecorder directory"
    exit 1
fi

# Make sure build_deploy_run.sh is executable
chmod +x ./build_deploy_run.sh

# Create a temporary script that will run for the specified duration
TEMP_SCRIPT=$(mktemp)
cat > "$TEMP_SCRIPT" << 'EOF'
#!/bin/bash
# Temporary script to run IMU recorder with timeout

# Function to cleanup on exit
cleanup() {
    echo ""
    echo "========================================"
    echo "Capture completed after $DURATION seconds"
    echo "Data saved to: log.txt"
    echo "========================================"
    exit 0
}

# Set up signal handlers
trap cleanup SIGTERM SIGINT

# Run the build_deploy_run.sh script
./build_deploy_run.sh "$DEVICE_ID" > log.txt 2>&1 &
BUILD_PID=$!

# Wait for the specified duration
sleep "$DURATION"

# Kill the build process
kill $BUILD_PID 2>/dev/null || true

# Wait a moment for cleanup
sleep 1

cleanup
EOF

# Make the temporary script executable
chmod +x "$TEMP_SCRIPT"

# Set the duration variable for the temporary script
export DURATION="$DURATION"
export DEVICE_ID="$DEVICE_ID"

echo "🚀 Starting IMU data capture..."
echo "Recording for $DURATION seconds..."
echo "Press Ctrl+C to stop early"
echo ""

# Clear log.txt before starting
echo "Clearing previous log data..."
> log.txt

# Run the temporary script
"$TEMP_SCRIPT"

# Clean up temporary script
rm -f "$TEMP_SCRIPT"

# Clean log.txt to only keep lines starting with "accel" or "gyro"
echo "Cleaning log data..."
if [ -f "log.txt" ]; then
    # Create a temporary file with only accel and gyro lines
    grep -E '^(accel|gyro),' log.txt > log_clean.txt 2>/dev/null || touch log_clean.txt
    # Replace original with cleaned version
    mv log_clean.txt log.txt
    echo "✅ Log cleaned - only accel and gyro data retained"
else
    echo "⚠️  No log.txt found to clean"
fi

echo "✅ Capture completed successfully!"
echo "📁 Data saved to: log.txt"
echo "📊 To view the data: cat log.txt"
