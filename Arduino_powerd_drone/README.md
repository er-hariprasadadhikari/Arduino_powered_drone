# AeroStable Drone Flight Controller

## 📌 Project Overview
**AeroStable** is a custom-built **Arduino-based flight controller** for a quadcopter drone, designed for academic research and DIY drone enthusiasts.  
It implements a complete flight control system using affordable, readily available components, with advanced features such as **altitude hold** and **IMU stabilization**.

---

## 🛠 Hardware Specifications

### Core Components
- **Flight Controller**: Arduino Uno R3  
- **IMU Sensor**: MPU6050 (3-axis Gyroscope + 3-axis Accelerometer)  
- **Barometric Sensor**: BMP280 (Altitude/Pressure Sensor)  
- **Motors**: 4× Brushless Motors (1000KV)  
- **Propellers**: 8-inch diameter  
- **ESCs**: 4× 30A Electronic Speed Controllers  
- **Radio System**: FlySky 2.4GHz Transmitter & Receiver  
- **Power**: LiPo Battery (3S–4S configuration)  

### Sensor Integration
- **MPU6050** → 6-axis motion tracking (attitude estimation)  
- **BMP280** → Atmospheric pressure for altitude hold  
- **I²C Communication** → Shared bus at 400 kHz  

---

## 🧑‍💻 Software Architecture

### Key Features
- Real-time IMU stabilization (complementary filter)  
- Altitude hold using barometer feedback  
- Custom **PID controllers** for roll, pitch, yaw, and altitude  
- Automatic transmitter calibration  
- Battery monitoring with voltage compensation  
- Auto-leveling and fail-safe recovery modes  

### Flight Modes
- **Stabilization Mode**: Self-leveling  
- **Altitude Hold**: Barometer-based height control  
- **Manual Mode**: Direct pilot control  

---

## ⚙️ Control System

### PID Configuration
```text
// Stabilization PIDs
Roll:     KP=1.3,  KI=0.04, KD=18.0
Pitch:    KP=1.3,  KI=0.04, KD=18.0
Yaw:      KP=4.0,  KI=0.02, KD=0.0
Altitude: KP=25.0, KI=0.1,  KD=50.0
```

### Motor Mixing (X-Configuration)
- **Motor 1**: Throttle – Pitch + Roll – Yaw  
- **Motor 2**: Throttle + Pitch + Roll + Yaw  
- **Motor 3**: Throttle + Pitch – Roll – Yaw  
- **Motor 4**: Throttle – Pitch – Roll + Yaw  

---

## 🔄 System Operation

### Initialization
1. **Hardware Check** (I²C verification)  
2. **Sensor Calibration** (2000-sample gyro averaging)  
3. **Receiver Setup** (channel mapping)  
4. **PID Parameter Load**  
5. **Safety Validation**  

### Main Control Loop
- **Frequency**: 250 Hz (4 ms cycle)  
- **Steps**:  
  1. Sensor reading → IMU + barometer  
  2. Attitude estimation (complementary filter)  
  3. PID computation (roll, pitch, yaw, altitude)  
  4. Motor command calculation  
  5. PWM output to ESCs  

### Altitude Hold
- Reference altitude set on activation  
- PID adjusts throttle for corrections  
- Barometer oversampling to reduce noise  

---

## 📂 File Structure
- **`AeroStable_Setup.ino`** → Setup, calibration, sensor initialization  
- **`AeroStable_FlightController.ino`** → Main flight control loop, PID, motor mixing  

### Key Functions
- `setup()` → Hardware & pre-flight checks  
- `loop()` → Real-time control logic  
- `computePID()` → Custom PID with anti-windup  
- `updateAltitudeControl()` → Barometer-based hold  
- `calculateMotorCommands()` → X-configuration mixing  
- `updateIMUData()` → Sensor acquisition + filtering  

---

## 🧪 Technical Implementation

### Sensor Fusion
- **Complementary Filter** → 0.9996 gyro / 0.0004 accel  
- **Euler Angles** for roll/pitch/yaw  
- Drift compensation using accelerometer reference  

### Interrupt Handling
- **Receiver Signals**: PCINT0 interrupts for PWM capture  
- **Motor Output**: Microsecond-accurate PWM  
- **Non-blocking design** for stable loop timing  

### Safety Features
- Motor PWM limits (1100–2000 µs)  
- Battery monitoring & compensation  
- Receiver signal validation  
- Fail-safe auto-landing on signal loss  

---

## ⚖️ Calibration Procedures

- **Transmitter**: Center sticks → detect neutral → validate channels  
- **Gyroscope**: 2000-sample averaging, static platform  
- **Barometer**: Reference at sea-level (1013.25 hPa), baseline altitude check  

---

## 📊 Performance
- **Control Frequency**: 250 Hz  
- **Latency**: < 4 ms sensor → motor output  
- **Attitude Stability**: ±0.5°  
- **Altitude Hold Accuracy**: ±0.5 m  
- **Power Consumption**: Optimized for longer flight  

---

## 🎯 Applications
- Academic research (control systems, UAV studies)  
- DIY drone building (Arduino-based alternative)  
- UAV prototyping & concept testing  
- STEM education (hands-on aerospace projects)  

---

## ⚠️ Safety Notes
- Always calibrate in a static, safe environment  
- Double-check wiring before powering on  
- Test in open outdoor areas  
- Monitor LiPo battery levels carefully  
- Add external fail-safes for autonomous operation  

---

## 🚀 Installation & Setup

### Required Libraries
```cpp
#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_BMP280.h>
```

### Wiring
- **MPU6050** → SDA=A4, SCL=A5, VCC=5V, GND=GND  
- **BMP280** → SDA=A4, SCL=A5, VCC=3.3V, GND=GND  
- **Receiver** → CH1=Pin 8, CH2=Pin 9, CH3=Pin 10, CH4=Pin 11  
- **ESCs** → Motor1=Pin 4, Motor2=Pin 5, Motor3=Pin 6, Motor4=Pin 7  

---

## 🤝 Contributing
This is an **academic open-source project**.  
Feel free to fork, improve functionality, or suggest enhancements via Pull Requests.  

---

## 📜 License
**Open Source – Academic Use Only**  

⚠️ *Operate only if familiar with RC aircraft and Arduino programming.*  
