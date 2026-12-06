# Rubi-Bot

A differential-drive ROS 2 robot built on a Bumperbot-style chassis. It runs **ROS 2 Jazzy** on **Ubuntu 24.04** on a Raspberry Pi, and an Arduino handles motor control and wheel encoders.

![Rubi-Bot](images/20261203_075633.jpg)

> **Status:** Bare bones. The robot drives under teleop with encoder feedback. Lidar, ToF sensors and a camera are being added.

---

## Hardware

| Component | Details |
|---|---|
| Compute | Raspberry Pi, Ubuntu 24.04 |
| Motor controller | Arduino (CH340 USB-serial, udev alias `/dev/arduino`) |
| Drive | 2 DC motors with encoders, 3D-printed wheels |
| Wheel separation | ~0.162 m |
| IMU | MPU-series IMU |
| Lidar (current) | MENGJIE STL-14P 360°, wired to the Pi GPIO UART (`/dev/ttyAMA0`) |
| Lidar (planned) | RPLIDAR A2M7 (already modeled in the URDF) |
| Power | Battery → buck converter → Pi via USB-A |

**Planned:** 2× VL53L0X ToF sensors (front-left and front-right) and a USB camera.

---

## Packages

| Package | Purpose |
|---|---|
| `rubibot_description` | URDF/xacro model, STL meshes, ros2_control xacro, RViz config |
| `rubibot_firmware` | C++ `ros2_control` hardware interface, serial port wrapper, MPU IMU driver, Arduino sketch |
| `rubibot_controller` | Controller config (diff drive), controller and teleop launch files |
| `rubibot_bringup` | Top-level launch for the real robot |
| `ldlidar_sl_ros2` | Vendored copy of the [LDROBOT lidar driver](https://github.com/ldrobotSensorTeam/ldlidar_sl_ros2) with a one-line build fix in `log_module.cpp` |

---

## Setup

### 1. Clone and build
```bash
mkdir -p ~/rubibot_ws && cd ~/rubibot_ws
git clone https://github.com/Dwilliestyle/Rubi-Bot.git src
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

### 2. Arduino udev rule
Create `/etc/udev/rules.d/99-rubibot.rules` so the Arduino always appears as `/dev/arduino`:
```
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="arduino", MODE="0666"
```
Then reload:
```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 3. Free the GPIO UART for the lidar
The STL-14P uses the Pi's serial pins, so the serial console has to be turned off. Remove `console=serial0,115200` from `/boot/firmware/cmdline.txt` and reboot. If the console stays on, the Pi won't boot with the lidar connected.

### 4. Flash the Arduino
Upload `rubibot_firmware/firmware/rubibot_control/rubibot_control.ino` with the Arduino IDE.

---

## Running

**Bring up the robot:**
```bash
ros2 launch rubibot_bringup robot.launch.py
```

**Drive it with teleop** (in a second terminal):
```bash
ros2 launch rubibot_controller teleop.launch.py
```

**Start the lidar** (not part of bringup yet):
```bash
ros2 launch ldlidar_sl_ros2 ld14p.launch.py
```

**View the model in RViz** (on the desktop):
```bash
ros2 launch rubibot_description display.launch.py
```

---

## Roadmap

- [x] Drive under teleop with encoder feedback
- [x] STL-14P lidar publishing `/scan`
- [ ] Add the lidar to the URDF and bringup
- [ ] VL53L0X ToF sensors (front-left and front-right)
- [ ] Camera
- [ ] SLAM and navigation
