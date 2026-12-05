# Ñ� Autonomous Two-Wheeled Self-Balancing Robot (LQR & RL)
[a Industrial-grade, two-wheeled inverted pendulum robot engineered with a custom 4-layer PCB (Flux.ai), ESP32-S3 (500 Hz FreeRTOS), MPU6500 IMU, JGA25-370 quadrature encoder motors, and TB6612FNG MOSFET H-Bridge, supervised by ROS 2 Jazzy, MuJoCo Digital Twin, and MATLAB/Python LQR.

## 🧧 As-Built Hardware Specifications
- MCU & RTOS: ESP32-S3-N8R8 (FreeRTOS @ 500 Hz)
- IMU Sensor: MPU6500 (0x68) over 400 kHz I2C
- Actuators: 2x JGA25-370 12V Gearmotors + Quadrature Hall Encoders (PCNT)
- Motor Driver: TB6612FNG MOSFET H-Bridge (20 kHz MCPSM)
- Power System: 3S 18650 +20A 'BMS + LM2596 5V Converter + ADC Monitor (GPIO 1)
- Total Mass: 0.700 kg (0.600 kg body + 0.100 kg wheels)
- Wheel Radius & Track: 33.5 mm radius, 145.0 mm track width
- Axle-to-CoG Lever: 56.5 mm (CoG height 90.0 mm - 33.5 mm)

## 📋 Repository Architecture
- sim/ : MuJoCo 4.0 Physics Simulation & LQR Embedded C-Header Generator
- matlab/ : Windows MATLAB LQR Design & Robustness Analyzer
- firmware/ : ESP-IDF v6.0.2 real-time control firmware
- ros2_ws/ : ROS 2 Jazzy Supervisory Stack, TF2 & RViz2
- data/ : Motor Sep-Response System Identification Logs
