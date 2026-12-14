# TELEOPERATION-OF-GIRAF-SURI-
# GIRAF: Motion Capture-Based Robot Teleoperation

**Stanford Biomimetics & Dexterous Manipulation Lab (BDML) | SURI Research Fellowship | Summer 2026**
<img width="679" height="677" alt="Screenshot 2026-12-14 at 5 34 34 PM" src="https://github.com/user-attachments/assets/58ef6f61-9cda-4d3a-bfc9-61a9a637a6ee" />


## Overview

This project develops an intuitive, real-time teleoperation system for GIRAF, a long-reach robotic manipulator. The system enables human operators to control the robot's end-effector through natural hand movements using custom 3D-printed controllers equipped with OptiTrack motion capture markers.

The goal is to improve the accessibility and efficiency of robotic manipulation while providing an interface for collecting human demonstration data for future robot learning applications.

The project integrates motion capture, robotic kinematics, real-time control, physics-based simulation, and physical hardware into an end-to-end teleoperation pipeline.

## Project Demonstrations

https://github.com/user-attachments/assets/6a1581a6-5635-4200-a745-99c214ac137e

https://github.com/user-attachments/assets/ac6a0f8f-5375-4c46-90f0-811115f92734

https://github.com/user-attachments/assets/b46c8483-7c29-491e-b6c0-92a1c0ab31c3

## Key Features

- **6-DoF Teleoperation:** Maps controller translation and orientation to the robot's end-effector in Cartesian space.
- **Real-Time Motion Capture:** Streams rigid-body position and quaternion orientation data through OptiTrack's NatNet protocol.
- **Jacobian-Based Inverse Kinematics:** Uses a 6×6 Jacobian pseudoinverse to convert Cartesian velocities into joint-space velocities.
- **Dynamic Motion Scaling:** Supports adjustable translational scaling for both precise manipulation and large-scale movements.
- **100 Hz Control Pipeline:** Integrates high-frequency ROS communication with physical robot control.
- **Multithreading:** Uses asynchronous input processing, thread synchronization, and shared-state management.
- **Hardware Integration:** Interfaces with MD80 motor controllers and Dynamixel wrist and gripper actuators.
- **Simulation-to-Hardware Development:** Prototypes and validates control algorithms in MuJoCo before hardware deployment.
- **Safety Mechanisms:** Implements foot-pedal engagement, stale-data detection, joint limits, velocity constraints, and motor shutdown handling.

## System Architecture

```text
Human Operator
      |
3D-Printed Motion Capture Controller
      |
OptiTrack Motion Capture System
      |
NatNet Data Streaming
      |
Real-Time Python Processing
      |
Coordinate Frame Transformation
& Dynamic Motion Scaling
      |
      +-------------------------+
      |                         |
MuJoCo Simulation        ROS Communication
      |                         |
Jacobian-Based           Hardware Receiver
Control                         |
                         6x6 Jacobian-Based IK
                                |
                         Joint-Space Commands
                                |
                   MD80 & Dynamixel Actuators
                                |
                         GIRAF Robot
```

## Technical Implementation

### 1. Motion Capture and Pose Estimation

Custom handheld controllers equipped with reflective markers are tracked through the OptiTrack motion capture system.

Rigid-body position and quaternion orientation data are streamed through NatNet, processed in Python, and transformed into the robot's coordinate frame.

Relative pose mapping allows operators to reposition their controllers without requiring a fixed absolute starting position.

### 2. Robot Kinematics and Task-Space Control

The control pipeline computes Cartesian position and orientation errors between the desired and current end-effector poses.

These errors are converted into a six-dimensional spatial velocity vector, which is mapped into joint-space velocities using the Jacobian pseudoinverse.

Joint velocities are then integrated into actuator position targets while respecting joint and velocity constraints.

### 3. Dynamic Motion Scaling

The system supports switching between 1× and 3× translational motion scaling during operation.

This enables operators to transition between fine-grained manipulation and larger workspace movements. Relative pose anchoring helps maintain continuity when changing the scaling factor.

### 4. Real-Time Software Architecture

The operator-side and hardware-side processes run in separate containerized environments and communicate through ROS.

The operator-side process handles motion capture, controller inputs, and relative pose commands, while the hardware-side process manages robotic kinematics, actuator communication, and physical robot control.

Asynchronous input processing and thread synchronization support responsive operation while maintaining separation between operator inputs and motor interfaces.

### 5. MuJoCo Simulation

A physics-based simulation of GIRAF provides an environment for developing and evaluating teleoperation algorithms before deployment on the physical robot.

The simulation supports Cartesian-space control, Jacobian-based inverse kinematics, controller tracking, motion scaling, and gripper manipulation.

### 6. Hardware Integration

The hardware control pipeline integrates:

- MD80-controlled arm joints
- Dynamixel wrist actuators
- Dynamixel gripper control
- Telescoping boom kinematics
- ROS-based joint-state feedback
- Foot-pedal engagement and disengagement

The physical control loop operates at a nominal frequency of 100 Hz.

## Operator Controls

| Input | Function |
|---|---|
| Controller translation | End-effector position |
| Controller rotation | End-effector orientation |
| Foot pedal | Enable or disengage motion tracking |
| Shift | Toggle between 1× and 3× position scaling |
| B | Open or close the gripper |

## Repository Structure

```text
TELEOPERATION-OF-GIRAF-SURI-
│
├── prelim work/
├── control_arm_w_keyboard_not_task_space
├── controller-pos-visualization
├── controller_w_keyboard_sim
├── keyboard_task_space
├── final_controller_sim
├── final_optitrak_software_reciever
├── final_optitrak_hardware_receiver.py
└── README.md
```

| File | Description |
|---|---|
| `prelim work/` | Initial experiments and development |
| `control_arm_w_keyboard_not_task_space` | Joint-space keyboard control |
| `controller-pos-visualization` | Real-time visualization of controller position and orientation |
| `controller_w_keyboard_sim` | Preliminary simulation and controller experiments |
| `keyboard_task_space` | Cartesian task-space keyboard control |
| `final_controller_sim` | OptiTrack-driven teleoperation in MuJoCo |
| `final_optitrak_software_reciever` | Operator-side motion capture processing and ROS publishing |
| `final_optitrak_hardware_receiver.py` | Hardware-side kinematics, actuator control, and ROS communication |

## Technologies

| Category | Technologies |
|---|---|
| Programming | Python, NumPy |
| Robotics Middleware | ROS |
| Simulation | MuJoCo |
| Motion Capture | OptiTrack, NatNet |
| Visualization | Matplotlib |
| Infrastructure | Docker, Linux |
| Concurrency | Multithreading, thread synchronization |
| Robot Control | Forward kinematics, inverse kinematics, Jacobian pseudoinverse |
| Hardware | MD80 motors, Dynamixel actuators, 3D-printed controllers |
| Mathematics | Quaternion algebra, rotation matrices, coordinate transformations |

## Results and Impact

The teleoperation system was developed to make long-reach robotic manipulation more intuitive and efficient than conventional keyboard-based control.

- Achieved approximately **4× improvement in task efficiency** during manipulation experiments.
- Developed an integrated pipeline connecting human motion capture to physical robot actuation.
- Supported precise manipulation through adjustable motion scaling.
- Established a foundation for collecting human demonstrations for imitation learning and autonomous robotic manipulation.

## Getting Started

Clone the repository:

```bash
git clone https://github.com/tiffanyzhangg/TELEOPERATION-OF-GIRAF-SURI-.git
cd TELEOPERATION-OF-GIRAF-SURI-
```

The simulation and hardware scripts require access to the GIRAF research environment, including the corresponding MuJoCo robot model, ROS packages, OptiTrack configuration, Docker environments, and hardware interfaces.

This repository contains research implementations and experimental control scripts rather than a standalone software package.

Physical hardware experiments should only be conducted in an appropriately configured and supervised robotics environment.

## Future Directions

- Extend teleoperation to coordinated bimanual manipulation.
- Collect structured human demonstration datasets.
- Integrate imitation learning for autonomous manipulation.
- Explore shared autonomy and human-in-the-loop robot learning.
- Evaluate system latency, tracking accuracy, and operator performance.

