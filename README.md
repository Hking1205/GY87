Code was written for STM32F303RE / STM32F3xx, but is also compatible with other STM32 microcontrollers.
<br><br>

## 🧭 GY-87 10DOF IMU Sensor Module

The GY-87 is a multi-sensor inertial measurement unit (IMU) combining accelerometer, gyroscope, magnetometer, and barometric pressure sensors in a single compact module.  
It is widely used in drones, robotics, and navigation systems requiring orientation and altitude estimation.

This module is ideal for flight controllers, stabilization systems, and sensor fusion applications.
<br><br>

## 🔧 Key Features
- 10DOF sensor module<br>
- 3-axis accelerometer + gyroscope (MPU6050)<br>
- 3-axis magnetometer (HMC5883L / QMC5883L variant)<br>
- Barometric pressure sensor (BMP180)<br>
- I2C communication interface<br>
- Compact and lightweight
<br><br>

## ⚙️ Sensor Components
- MPU6050 → Accelerometer + Gyroscope<br>
- HMC5883L / QMC5883L → Magnetometer (compass)<br>
- BMP180 → Barometer (altitude estimation)
<br><br>

## ⚡ Electrical Characteristics
- Supply Voltage: 3.3V – 5V (module dependent)<br>
- Logic Level: 3.3V recommended for STM32<br>
- Interface: I2C<br>
- Typical I2C Addresses:<br>
  - MPU6050 → 0x68 / 0x69<br>
  - Magnetometer → 0x1E (HMC) or 0x0D (QMC)<br>
  - BMP180 → 0x77
<br><br>

## 📡 STM32 Integration
Fully compatible with STM32 MCUs including:<br>
STM32F303RE, STM32F333xx<br>
Any STM32 with I2C peripheral support
<br><br>

Typical wiring:<br>
VCC → 3.3V<br>
GND → GND<br>
SCL → I2C_SCL (e.g., PB6 / PB8)<br>
SDA → I2C_SDA (e.g., PB7 / PB9)
<br><br>

## 🧠 Data Provided
- Linear acceleration (X, Y, Z)<br>
- Angular velocity (roll, pitch, yaw rates)<br>
- Magnetic heading (compass direction)<br>
- Pressure and altitude estimation
<br><br>

## 🧪 Typical Use Cases
- Drone flight stabilization (attitude estimation)<br>
- AHRS / sensor fusion systems<br>
- Robotics orientation tracking<br>
- Altitude estimation (barometer-based)<br>
- Navigation and motion analysis
<br><br>

## ⚠️ Notes
- Always perform sensor calibration (gyro bias, accel offsets)<br>
- Use sensor fusion (Complementary or Kalman filter) for stable orientation<br>
- Some modules ship with QMC5883L instead of HMC5883L<br>
- Keep I2C wires short to reduce noise<br>
- Use pull-up resistors on SDA/SCL if not included<br>
