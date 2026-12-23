# Self-Balancing Robot

A two-wheeled self-balancing robot developed using embedded systems, inertial sensing, and PID-based feedback control.

## Project Overview

This project focuses on designing and developing a two-wheeled robot capable of maintaining its upright position using real-time orientation measurements and closed-loop motor control.

The robot uses an MPU6050 IMU to measure angular motion and estimate its tilt angle. A PID controller processes the angle error and generates corrective motor commands to maintain balance.

## Hardware Components

- Microcontroller: Arduino Nano / ESP32 (specify the board used)
- MPU6050 6-axis IMU sensor
- L298N motor driver
- Two DC geared motors
- Robot chassis and wheels
- Battery pack
- Connecting wires and mounting hardware

## Working Principle

1. The MPU6050 measures acceleration and angular velocity.
2. Sensor readings are processed to estimate the robot's tilt angle.
3. The estimated angle is compared with the desired upright reference angle.
4. The PID controller calculates the corrective output.
5. The motor driver controls the two DC motors to move the robot and restore balance.
6. This feedback loop continuously runs to keep the robot upright.

## Control System

The project uses PID (Proportional-Integral-Derivative) control.

- Proportional: Responds to the current tilt error.
- Integral: Compensates for accumulated error.
- Derivative: Helps reduce oscillations by responding to the rate of change of error.

## Software and Tools

- Embedded C/C++
- Arduino IDE / ESP32 development environment
- MPU6050 sensor interfacing
- PID control
- Serial debugging and parameter tuning

## Project Objectives

- Achieve stable two-wheel balancing.
- Implement real-time IMU-based angle estimation.
- Tune PID parameters for responsive motor control.
- Improve balance recovery and reduce oscillations.
- Understand practical closed-loop control in mobile robotics.

## Future Improvements

- Improved sensor fusion and angle estimation.
- Wireless monitoring and PID tuning.
- Position-hold functionality.
- Better motor control and reduced mechanical vibrations.
- Integration of additional robotics capabilities.

## Project Status

Development and experimentation.

## Author

**Vinay Pradeep Fonde**

B.Tech – Electronics and Telecommunication Engineering

Interested in Robotics, Embedded Systems and Autonomous Systems.
