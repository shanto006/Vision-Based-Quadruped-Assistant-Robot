# 🕷️ Vision-Based Quadruped Assistant Robot for Search and Rescue Applications

A Wi-Fi-controlled, 12-DOF quadruped robot developed for preliminary search and reconnaissance in hazardous environments, featuring remote locomotion control and real-time visual monitoring.

---

## 📌 Project Overview

This project presents the development of a four-legged quadruped assistant robot designed to support search and reconnaissance operations in hazardous environments.

The robot uses an ESP32-S3 microcontroller for locomotion control, a PCA9685 servo driver to operate twelve MG90S servo motors, and an ESP32-CAM module for live video streaming.

A web-based control interface allows operators to remotely control the robot through Wi-Fi and monitor its surroundings using a live camera feed.

The main goal is to develop a remotely operated robotic platform that can assist rescue teams in inspecting areas that may be difficult or unsafe for humans to access.

## 🎯 Objectives

- Develop a 12-DOF quadruped robot.
- Implement Wi-Fi-based remote locomotion control.
- Integrate a camera module for live visual monitoring.
- Develop a web-based robot control interface.
- Evaluate basic locomotion performance through practical testing.

## ✨ Key Features

- Four-legged quadruped structure.
- 12 Degrees of Freedom (12-DOF).
- Wi-Fi-based remote control.
- Forward and backward movement.
- Left and right turning.
- Live video streaming using ESP32-CAM.
- Web-based control interface.
- Emergency stop functionality.

## 🛠️ Hardware Components

| Component | Quantity | Purpose |
|---|---:|---|
| ESP32-S3 SuperMini | 1 | Main microcontroller |
| PCA9685 Servo Driver | 1 | PWM servo control |
| MG90S Servo Motor | 12 | Joint actuation |
| ESP32-CAM | 1 | Live video monitoring |
| Buck Converter (XL4015) | 1 | DC voltage regulation |
| LiPo Battery | 1 | Power supply |
| PLA Chassis | 1 | Robot body structure |

## 💻 Software and Technologies

- Arduino IDE
- C/C++
- HTML
- CSS
- JavaScript
- Wi-Fi Communication
- HTTP API
- I2C Communication

## ⚙️ System Architecture

The system consists of two main functional sections:

**1. Locomotion Control**

The operator sends movement commands through the web interface. The ESP32-S3 receives the commands over Wi-Fi and communicates with the PCA9685 servo driver. The driver generates PWM signals to control the twelve servo motors.

**2. Visual Monitoring**

The ESP32-CAM captures the surrounding environment and provides a live video stream that can be viewed through the web interface.

### System Workflow

Operator → Web Interface → Wi-Fi / HTTP → ESP32-S3 → PCA9685 → Servo Motors → Robot Movement

ESP32-CAM → Live Video Stream → Web Interface → Operator

## 📐 Mechanical Specifications

| Parameter | Specification |
|---|---|
| Robot Type | Quadruped |
| Number of Legs | 4 |
| Degrees of Freedom | 12 |
| Body Material | 3D-Printed PLA |
| Dimensions | 22 × 20 × 9 cm |
| Approximate Weight | 350 g |

## ⚠️ Limitations

- Directional deviation during locomotion.
- Limited outdoor testing.
- No autonomous navigation.
- No implemented autonomous obstacle avoidance.
- Further improvements are required for more stable movement on complex terrain.

## 🚀 Future Improvements

- IMU-based balance correction.
- Improved and optimized walking gait.
- Vision-based obstacle detection.
- Better movement on uneven terrain.
- Extended performance and endurance testing.

## 📁 Repository Structure

```text
vision-based-quadruped-assistant-robot/
│
├── Firmware/
│   └── ESP_S3.ino
│
├── Web-Controller/
│
├── Hardware/
│   ├── README.md
│   ├── Circuit-Diagram.png
│   └── Components/
│
├── Images/
│
├── Documentation/
│
├── README.md
└── LICENSE
```

## 👨‍💻 About the Developer

[**Saiful Islam Shanto**](https://www.linkedin.com/in/shanto006/)

Department of Mechatronics Engineering  
Khulna University of Engineering & Technology (KUET), Bangladesh.

## 📄 License

This project is licensed under the MIT License. See the `LICENSE` file for details.

---

⭐ If you find this project interesting, feel free to explore the repository and its documentation.
