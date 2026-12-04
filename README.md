# STM32-Based 5-DOF Robotic Arm
### Mechanical Analysis, Kinematics, Electronics & Control

## 1. Project Overview

The **STM32-Based 5-DOF Robotic Arm** is a mechatronics engineering project that integrates mechanical assembly, mathematical modeling, electronics, embedded systems, and software development.

The robotic arm is powered by an **STM32F103C8T6 microcontroller** and equipped with six servo motors: five controlling the robotic joints and one dedicated to the end-effector gripper.

The project focuses on applying robotics and mechatronics concepts to develop a system capable of controlled joint movement, position-based motion, and interactive simulation.

## Project Status

This project is **under active development** as part of the
**RobotyLAB Community – Cohort 2**. Some features are still being built and tested.

## Found a Bug or Have an Idea?

If you run into any issues or have suggestions, please open an
[Issue](https://github.com/Robotylab-Community/timsah-robotic-arm/issues).
We'd love your feedback! 
## 2. System Specifications

| Parameter | Description |
|---|---|
| Robot Configuration | 5 Degrees of Freedom (5-DOF) |
| Microcontroller | STM32F103C8T6 |
| Number of Servo Motors | 6 |
| Joint Configuration | 5 Robotic Joints + 1 Gripper |
| End Effector | Servo-Controlled Gripper |
| Control Interface | Python & Tkinter |
| Communication | UART Serial Communication |
| Servo Control | PWM |
| Servo Driver | PCA9685 |

## 3. Mechanical Design & Assembly

The mechanical part involves assembling and integrating the robotic arm components and servo motors.

Main engineering activities include:

- Mechanical assembly and component integration.
- Servo motor installation and joint configuration.
- Mechanical movement range considerations.
- Servo angle calibration and testing.
- Integration of the end-effector gripper.

### Original Design Acknowledgment

The mechanical design was based on an existing design by **Fabrizio (FABRI_CREATOR)**.

Credit and appreciation to the original creator for providing the mechanical design reference used in this project.

The team's contributions focused on mechanical assembly, integration, engineering analysis, electronics, programming, and control system development.

## 4. Kinematic & Dynamic Analysis

The robotic arm's mathematical model was developed to study its geometry, joint relationships, and end-effector positioning.

### Denavit–Hartenberg (DH) Modeling

- Definition of coordinate frames.
- Determination of DH parameters.
- Development of the DH parameter table.
- Mathematical representation of joint transformations.

### Forward Kinematics (FK)

Determines the end-effector position based on the given joint angles.

### Inverse Kinematics (IK)

Calculates the required joint angles to reach a specified target position.

### Dynamic Analysis

Study of the robotic arm's dynamic behavior during movement.

### Kinematics Programming

The mathematical derivations and kinematic calculations were translated into programming code for practical implementation and integration into the control system.

## 5. Electronics & Embedded Systems

The electronic control architecture is based on the STM32F103C8T6 microcontroller and servo motor control circuitry.

Main components and concepts:

- STM32F103C8T6 microcontroller.
- Servo motors for joint actuation.
- PWM signal generation for servo positioning.
- UART serial communication.
- PCA9685 servo driver integration.
- I2C communication.
- Physical wiring and electronics integration.

## 6. Python Control Interface

### RobotyLAB Control Center

A graphical control interface was developed using **Python and Tkinter** to provide interactive control and visualization of the robotic arm.

Main functionalities include:

- Manual joint control using interactive sliders.
- Forward Kinematics and Inverse Kinematics integration.
- Cartesian target position input (Px, Py, Pz).
- Joint angle calculation for Base, Shoulder, and Elbow.
- 3D robotic arm visualization.
- Interactive simulation without physical hardware connection.
- Distance-based forward and backward movement.
- Home Position and predefined motion presets.
- Emergency Stop functionality.
- Gripper opening and closing control.
- Serial communication between the Python interface and STM32.

## 7. Technologies & Tools

| Category | Technologies |
|---|---|
| Microcontroller | STM32F103C8T6 |
| Actuators | Servo Motors |
| Servo Driver | PCA9685 |
| Programming Languages | Python, Embedded C/C++ |
| GUI Framework | Tkinter |
| Communication Protocols | UART, I2C |
| Control Signal | PWM |
| Robotics Concepts | FK, IK, DH Modeling |
| Engineering Analysis | Dynamic Analysis |
| Visualization | 3D Simulation |

## 8. Team Contributions

### Dalia
**Mechanical Assembly, Kinematics & Electronics Integration**

- Mechanical assembly and component integration.
- Kinematic and dynamic analysis.
- DH parameter modeling and DH table development.
- Mathematical derivation and programming of kinematic calculations.
- Forward and Inverse Kinematics code development.
- Motion simulation and servo calibration.
- Electronics integration and physical wiring.

### Helen
**Python Development, Control Interface & Simulation**

- Development of RobotyLAB Control Center using Python and Tkinter.
- Integration of the previously developed kinematics code.
- Implementation of FK and IK functionalities within the control interface.
- 3D visualization and interactive simulation.
- Manual joint control and motion presets.
- Serial communication development.
- Electronics wiring diagram preparation.

### Khadija
**Embedded Systems & Microcontroller Programming**

- STM32F103 microcontroller programming.
- PWM-based servo control.
- UART communication.
- PCA9685 integration.
- I2C communication.

## 9. Project Repository Structure

The repository is organized into the following main sections:

```text
timsah-robotic-arm/
│
├── Hardware/
│   ├── Mechanical/
│   └── Electronics/
│
├── Software/
│   ├── Kinematics/
│   ├── Embedded_STM32/
│   └── Python_GUI/
│
├── Documentation/
│
├── Media/
│   ├── Photos/
│   └── Videos/
│
└── README.md
```

## 10. Project Gallery

Project photographs, mechanical assembly references, electronics diagrams, and demonstration videos will be added here.

## 11. Future Improvements

- Improving motion accuracy and repeatability.
- Enhancing trajectory planning.
- Expanding inverse kinematics capabilities.
- Developing advanced motion control strategies.
- Integrating additional sensors and feedback systems.

## 12. Acknowledgment

This project represents a collaborative engineering effort combining mechanical engineering, robotics, electronics, embedded systems, and software development.

Special thanks to the original mechanical design creator, **Fabrizio (FABRI_CREATOR)**, for the design reference.

---

**Project:** STM32-Based 5-DOF Robotic Arm

**Field:** Mechatronics Engineering

**Focus Areas:** Robotics, Kinematics, Embedded Systems, Electronics & Software Development.
## 12. License
The mechanical design is © Fabrizio (FABRI_CREATOR) and is not included in this repository. Only our code and documentation are licensed under Apache 2.0.

#Robotics #MechatronicsEngineering #STM32 #RoboticArm #Kinematics #EmbeddedSystems
