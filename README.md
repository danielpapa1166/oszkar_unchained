# Oszkar Unchained

> Spring 2024 hobby robotics project  
> Controlling a commercial robot vacuum cleaner via Android over Bluetooth

---

## 📖 Overview

**Oszkar Unchained** is a hobby project developed in **Spring 2024** with the goal of gaining full external control over a commercial robot vacuum cleaner.

The project demonstrates how a consumer-grade robotic platform can be repurposed and controlled through a custom **Android application** using **Bluetooth communication**.

The system enables both manual driving and basic autonomous navigation using odometry.

---

## 🎯 Project Goals

The primary objective was to bypass the standard vendor application and implement direct, low-level motion control.

Implemented capabilities:

- 🎮 Manual joystick-based driving
- 📍 Point-to-point navigation
- 📐 2D fixed target positioning using odometry
- 🔄 Real-time wireless command streaming

---

## 🏗 System Architecture

Control Flow:
Android App -> Bluetooth -> Robot Interface Layer -> Motion Controller -> Motors + Odometry Feedback


The Android application acts as the control interface, transmitting motion commands over Bluetooth.  
The robot executes these commands using onboard motor drivers and sensor feedback.

---

## 🚗 Control Modes

### 1️⃣ Joystick Control

- Real-time velocity command streaming
- Differential drive control
- Direct manual navigation
- Continuous command update loop

### 2️⃣ Point-to-Point Control

- Fixed 2D target coordinates `(x, y)`
- Odometry-based pose estimation `(x, y, θ)`
- Closed-loop motion toward target
- Differential drive kinematics

This mode demonstrates basic mobile robot navigation using dead reckoning without external localization systems.

---

## ⚙️ Technical Highlights

- Android Bluetooth communication (SPP profile)
- Differential drive kinematics
- 2D pose tracking `(x, y, θ)`
- Velocity command abstraction
- Real-time control loop implementation
- Basic closed-loop navigation logic

---

## 🧠 Key Concepts Applied

- Mobile robot kinematics
- Odometry-based localization
- Embedded system interfacing
- Wireless protocol integration
- Control systems fundamentals

---

## 📚 Learning Outcomes

This project provided hands-on experience in:

- Low-level motion control
- Robot navigation logic
- Wireless embedded communication
- Android hardware interfacing
- Practical robotics system design

---

## 🚦 Project Status

Completed as a hobby project in **Spring 2024**.

Developed for experimentation, learning, and proof-of-concept purposes.

---

## 🔮 Possible Future Improvements

- Sensor fusion (IMU integration)
- External localization (SLAM / camera-based)
- PID tuning improvements
- Obstacle-aware path planning
- ROS integration

---

## 📄 License

This project is released for educational and experimental purposes.
