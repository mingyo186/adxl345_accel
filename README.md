# ADXL345 Accelerometer — ROS2 Jazzy Driver (I2C)

ROS2 Jazzy driver for the **Analog Devices ADXL345** 3-axis digital accelerometer over I2C.
Publishes `sensor_msgs/Imu` with linear acceleration data.

## Features

- Publishes `sensor_msgs/Imu` on `accel/data_raw`
- `fake_mode` for testing without hardware (random Gaussian data)
- Full resolution (13-bit, 3.9 mg/LSB) and 10-bit mode support
- Configurable range: ±2g / ±4g / ±8g / ±16g
- Configurable data rate: 6.25 Hz ~ 3200 Hz
- Runtime `publish_rate` change via `ros2 param set`
- Calibration and reset services

## Prerequisites

- ROS 2 Jazzy
- Python 3
- `smbus2` (only for real hardware: `pip install smbus2`)

## Installation

```bash
cd ~/ros2_ws
colcon build --packages-select adxl345_accel --symlink-install
source install/setup.bash
```

## Usage

### Launch (fake mode — default)

```bash
ros2 launch adxl345_accel adxl345_launch.py
```

### Run node directly

```bash
ros2 run adxl345_accel adxl345_node.py
```

### Real hardware (Raspberry Pi)

```bash
ros2 launch adxl345_accel adxl345_launch.py \
  params_file:=path/to/your_params.yaml
```

Set `fake_mode: false` in your YAML file.

### YAML parameter override

```bash
ros2 launch adxl345_accel adxl345_launch.py \
  params_file:=/path/to/custom_params.yaml
```

### Verify output

```bash
ros2 topic echo /accel/data_raw
```

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `fake_mode` | bool | `true` | Generate random data without hardware |
| `i2c_bus` | int | `1` | I2C bus number (`/dev/i2c-N`) |
| `device_address` | int | `0x53` | I2C address (ALT: `0x1D`) |
| `publish_rate` | float | `50.0` | Publishing rate in Hz (runtime changeable) |
| `frame_id` | string | `accel_link` | TF frame ID |
| `accel_range` | int | `0` | 0=±2g, 1=±4g, 2=±8g, 3=±16g |
| `full_resolution` | bool | `true` | 13-bit full resolution mode |
| `data_rate` | int | `0x0A` | BW_RATE register (0x0A = 100 Hz) |
| `accel_covariance` | float | `0.04` | Diagonal covariance (m²/s⁴) |

## Services

| Service | Type | Description |
|---------|------|-------------|
| `accel/calibrate` | `std_srvs/srv/Trigger` | Collect samples for 2 s, compute accel bias (gravity-compensated) |
| `accel/reset` | `std_srvs/srv/Trigger` | Clear bias, reinitialize sensor |

## Package Structure

```
adxl345_accel/
├── CMakeLists.txt
├── package.xml
├── config/
│   └── adxl345_params.yaml
├── launch/
│   └── adxl345_launch.py
├── adxl345_accel/
│   ├── __init__.py
│   └── adxl345_driver.py
├── nodes/
│   └── adxl345_node.py
├── test/
│   └── test_adxl345_node.py
├── .gitignore
├── LICENSE
├── CONTRIBUTING.md
└── README.md
```

## Test Results

Tested on Ubuntu 24.04 (WSL2) with `fake_mode: true`.

| Test Category | Test | Result |
|---|---|---|
| **Topics** | `accel/data_raw` publishes `sensor_msgs/Imu` | PASS |
| **Services** | `accel/calibrate` returns `success=True` | PASS |
| **Services** | `accel/reset` returns `success=True` | PASS |
| **Parameters** | `publish_rate` runtime change | PASS |
| **Shutdown** | Clean exit | PASS |
| **Linting** | pep257, flake8, copyright, xmllint | PASS |

## License

MIT
