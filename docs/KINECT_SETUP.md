# Kinect v2 Setup Guide

This guide covers the complete setup of Xbox Kinect v2 with libfreenect2 and NiTE2 on Linux.

## Hardware Requirements

### Xbox Kinect v2 Sensor
- Xbox One Kinect sensor (model 1520)
- Kinect Adapter for Windows/PC (if using Xbox version)
- OR Kinect for Windows v2 (includes USB adapter)

### USB Controller
**Critical**: Kinect v2 requires USB 3.0 with specific controllers:
- ✅ **Supported**: Intel, NEC/Renesas chipsets
- ❌ **Not Supported**: ASMedia, Etron, Fresco Logic
- ⚠️ **Mixed Results**: Texas Instruments

**Check your USB controller**:
```bash
lsusb -t
lspci | grep USB
```

Look for Intel xHCI or NEC/Renesas controllers.

## Software Dependencies

### 1. libfreenect2

```bash
# Install dependencies
sudo apt-get install build-essential cmake pkg-config
sudo apt-get install libusb-1.0-0-dev
sudo apt-get install libturbojpeg0-dev
sudo apt-get install libglfw3-dev
sudo apt-get install libva-dev libjpeg-dev

# OpenGL
sudo apt-get install libgl1-mesa-dev

# OpenCL (for GPU acceleration)
sudo apt-get install ocl-icd-opencl-dev

# Clone and build
cd ~/src
git clone https://github.com/OpenKinect/libfreenect2.git
cd libfreenect2
mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=$HOME/freenect2
make -j$(nproc)
make install

# Set up udev rules
sudo cp ../platform/linux/udev/90-kinect2.rules /etc/udev/rules.d/
```

### 2. OpenNI2

```bash
# Install from package repository
sudo apt-get install libopenni2-dev

# OR build from source:
cd ~/src
git clone https://github.com/occipital/OpenNI2.git
cd OpenNI2
make -j$(nproc)
sudo ln -s $PWD/Bin/x64-Release/libOpenNI2.so /usr/local/lib/
sudo ln -s $PWD/Include /usr/local/include/openni2
sudo ldconfig
```

### 3. NiTE2

NiTE2 is proprietary but archived versions are available:

```bash
# Download NiTE 2.2
cd ~/src
wget https://sourceforge.net/projects/roboticslab/files/External/nite/NiTE-Linux-x64-2.2.tar.bz2
tar xjf NiTE-Linux-x64-2.2.tar.bz2

# Install
cd NiTE-Linux-x64-2.2
sudo cp Include/* /usr/local/include/
sudo cp Redist/libNiTE2.so /usr/local/lib/
sudo ldconfig

# Copy NiTE data files
sudo mkdir -p /usr/local/share/nite2
sudo cp -r Redist/NiTE2 /usr/local/share/nite2/
```

**Verify installation**:
```bash
# Check libraries
ldconfig -p | grep -i nite
ldconfig -p | grep -i openni

# Expected output:
# libNiTE2.so (libc6,x86-64) => /usr/local/lib/libNiTE2.so
# libOpenNI2.so (libc6,x86-64) => /usr/lib/x86_64-linux-gnu/libOpenNI2.so
```

### 4. libfreenect2 OpenNI2 Driver

```bash
cd ~/src/libfreenect2/build
sudo make install-openni2
```

This installs the driver to `/usr/lib/x86_64-linux-gnu/OpenNI2/Drivers/`

## Device Setup

### 1. Connect Hardware

1. Plug Kinect adapter into power outlet
2. Connect Kinect to adapter
3. Connect USB 3.0 to computer
4. Wait for device to initialize (~10 seconds)

### 2. Verify Detection

```bash
# Check if device is detected
lsusb | grep Microsoft

# Expected output:
# Bus 002 Device 002: ID 045e:02c4 Microsoft Corp. Xbox NUI Sensor
# Bus 002 Device 003: ID 045e:02d8 Microsoft Corp. ...
# Bus 002 Device 004: ID 045e:02d9 Microsoft Corp. ...
```

You should see 3-4 Microsoft devices (main sensor + audio + other components).

### 3. Test libfreenect2

```bash
cd ~/src/libfreenect2/build
./bin/Protonect

# You should see:
# [Info] [Freenect2Impl] enumerating devices...
# [Info] [Freenect2Impl] found valid Kinect v2 @2:X with serial XXXXXXXXX
# [Info] [Freenect2Impl] found 1 devices
# [Info] [Freenect2DeviceImpl] opened
# [Info] [Freenect2DeviceImpl] started
```

If you see RGB and depth windows, libfreenect2 is working!

### 4. Test NiTE2

```bash
cd ~/src/NiTE-Linux-x64-2.2/Samples/Bin

# Copy libfreenect2 driver to NiTE samples
cp /usr/lib/x86_64-linux-gnu/OpenNI2/Drivers/libfreenect2-openni2.so* OpenNI2/Drivers/

# Run UserViewer
./UserViewer

# Stand in front of Kinect
# Raise arms to calibrate
# You should see skeleton tracking overlay
```

## Troubleshooting

### "No devices found"

**Check USB connection**:
```bash
lsusb -v -d 045e:02c4

# If this errors, USB isn't working
```

**Solutions**:
- Try different USB 3.0 port
- Check USB controller compatibility
- Ensure power adapter is connected
- Try different USB cable
- Update USB 3.0 drivers

### "Permission denied"

**Fix udev rules**:
```bash
# Check if rules exist
ls -l /etc/udev/rules.d/90-kinect2.rules

# If not, copy them
sudo cp ~/src/libfreenect2/platform/linux/udev/90-kinect2.rules /etc/udev/rules.d/

# Reload rules
sudo udevadm control --reload-rules
sudo udevadm trigger

# Replug Kinect
```

**Verify permissions**:
```bash
ls -l /dev/bus/usb/002/002  # Adjust bus/device numbers

# Should show: crw-rw-rw-
```

### "Failed to open device"

**Check if device is already in use**:
```bash
# Kill any processes using Kinect
pkill Protonect
pkill UserViewer

# Check for freenect processes
ps aux | grep freenect
```

### USB Bandwidth Issues

If you get transfer errors or low frame rates:

```bash
# Increase USB buffer size (temporary)
sudo sh -c 'echo 128 > /sys/module/usbcore/parameters/usbfs_memory_mb'

# Make permanent: edit /etc/default/grub
# Add: usbcore.usbfs_memory_mb=128
# Then: sudo update-grub && sudo reboot
```

### NiTE Calibration Fails

**Troubleshooting steps**:
1. **Lighting**: Ensure good, even lighting
2. **Distance**: Stand 1.5-2.5 meters from sensor
3. **Pose**: Try the "Psi pose" (arms raised in Y-shape)
4. **Space**: Ensure full body is visible
5. **Clothing**: Wear fitted clothing, avoid reflective materials
6. **Background**: Simple, non-cluttered background helps

**Check NiTE data**:
```bash
# Ensure NiTE2 directory exists
ls -l /usr/local/share/nite2/NiTE2/

# Should contain:
# Features_1_1.lbd
# Features_1_2.lbd
# h.dat
# s.dat
```

### OpenGL/GPU Issues

If you see "OpenGL processor failed":

```bash
# Test with CPU pipeline instead
./bin/Protonect cpu

# Check OpenGL
glxinfo | grep "OpenGL version"

# Install proper graphics drivers
# For NVIDIA: sudo apt-get install nvidia-driver-XXX
# For AMD: sudo apt-get install mesa-vulkan-drivers
```

## Performance Optimization

### 1. Enable GPU Acceleration

```bash
# OpenCL (for AMD/Intel)
sudo apt-get install ocl-icd-opencl-dev opencl-headers

# CUDA (for NVIDIA)
# Install CUDA toolkit from NVIDIA website

# Rebuild libfreenect2 with:
cmake .. -DENABLE_OPENCL=ON -DENABLE_CUDA=ON
make -j$(nproc)
```

### 2. Test Different Pipelines

```bash
./bin/Protonect cpu     # CPU only (slowest, most compatible)
./bin/Protonect gl      # OpenGL (good for most systems)
./bin/Protonect cl      # OpenCL (AMD/Intel GPUs)
./bin/Protonect cuda    # CUDA (NVIDIA GPUs, fastest)
```

### 3. Optimize USB

```bash
# Dedicated USB controller for Kinect
# Connect Kinect alone on USB 3.0 controller
# Avoid USB hubs
```

## Multi-Kinect Setup

To use multiple Kinects:

```bash
# List all devices
./bin/Protonect -list

# Use specific device by serial
./bin/Protonect <serial_number>
```

**Note**: Each Kinect requires dedicated USB 3.0 bandwidth. Use separate USB controllers if possible.

## Environment Variables

Useful environment variables for debugging:

```bash
# Enable libusb debug output
export LIBUSB_DEBUG=3

# Set NiTE data path
export NITE2_REDIST=/usr/local/share/nite2

# Set OpenNI drivers path
export OPENNI2_DRIVERS_PATH=/usr/lib/x86_64-linux-gnu/OpenNI2/Drivers
```

## Verification Checklist

Before using with this project, verify:

- [ ] `lsusb` shows Kinect (045e:02c4)
- [ ] Device permissions are correct (crw-rw-rw-)
- [ ] libfreenect2 Protonect shows RGB and depth
- [ ] NiTE2 UserViewer shows skeleton tracking
- [ ] OpenNI2 driver can access Kinect
- [ ] No USB errors in `dmesg`

## Additional Resources

- libfreenect2: https://github.com/OpenKinect/libfreenect2
- OpenNI2: https://github.com/occipital/OpenNI2
- NiTE2 documentation: (archived)
- Ubuntu Kinect guide: https://wiki.ubuntu.com/Kinect

## Getting Help

If you encounter issues:

1. Check `dmesg` for USB errors: `dmesg | grep -i kinect`
2. Run Protonect with debug: `LIBUSB_DEBUG=3 ./bin/Protonect`
3. Check OpenKinect community: https://github.com/OpenKinect/libfreenect2/issues
4. Create issue on this repo: https://github.com/yourusername/kinect-humanoid-bridge/issues
