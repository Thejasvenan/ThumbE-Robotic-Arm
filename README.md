
# ThumbE — 4-DOF Articulated Robotic Arm

### Design, Simulation, Fabrication and Control of a Desktop Robotic Manipulator

![Project](https://img.shields.io/badge/Project-ME3261-blue)
![Version](https://img.shields.io/badge/Prototype-Mark_IV-orange)
![Platform](https://img.shields.io/badge/Platform-Raspberry_Pi_%26_Arduino-red)
![CAD](https://img.shields.io/badge/CAD-SOLIDWORKS-red)
![Language](https://img.shields.io/badge/Language-Python_%7C_C%2B%2B_%7C_MATLAB-blue)

<p align="center">
  <img src="Photos%20and%20Videos/Screenshot%202026-11-15%20225343.png" width="55%">
</p>

<p align="center">
  <i>ThumbE — Mark IV Robotic Arm</i>
</p>

## Project Overview

**ThumbE** is a 4-degree-of-freedom articulated robotic arm developed as an individual Mechatronic System Design Project under the module **ME3261** at the Department of Mechanical Engineering, University of Moratuwa, Sri Lanka.

The project focuses on the development of a desktop robotic manipulator incorporating intuitive teaching, motion recording and playback, and vision-assisted pick-and-place operations.

The system integrates mechanical design, mathematical modelling, structural and dynamic simulations, embedded control, additive manufacturing and computer vision within a unified mechatronic architecture.

The robotic arm underwent multiple design iterations, progressing from initial conceptual models to the **Mark IV physical prototype**.

## Key Features

- 4-DOF articulated robotic configuration
- Kinesthetic teaching and motion recording
- Recorded motion playback
- Belt-driven joint transmission
- Embedded motor control
- Raspberry Pi and Arduino-based control architecture
- Additively manufactured mechanical components
- Forward and inverse kinematic modelling
- Structural finite element analysis
- Multibody dynamic simulation
- Colour-based object recognition for sorting applications

## Mechanical Design

The robotic manipulator consists of four revolute joints and an independently actuated gripper.

| Joint | Configuration | Function |
| :--- | :--- | :--- |
| J1 | Base Yaw | Horizontal rotation |
| J2 | Shoulder Pitch | Upper-arm positioning |
| J3 | Elbow Pitch | Arm extension and positioning |
| J4 | Wrist Pitch | End-effector orientation |
| Gripper | Independent Actuation | Object manipulation |

### Design Evolution

The mechanical architecture was progressively refined through four major design iterations, considering workspace requirements, structural integrity, actuator requirements, transmission mechanisms, manufacturability and system integration.

| Mark I | Mark II |
| :---: | :---: |
| ![Mark I](Photos%20and%20Videos/CAD1.png) | ![Mark II](Photos%20and%20Videos/Screenshot%202026-09-18%20003238.png) |
| Initial conceptual design | Mechanical architecture refinement |

| Mark III | Mark IV |
| :---: | :---: |
| ![Mark III](Photos%20and%20Videos/Screenshot%202026-10-29%20173505.png) | ![Mark IV](Photos%20and%20Videos/Screenshot%202026-11-30%20222244.png) |
| Fabrication-oriented design | Final prototype design |

All design iterations and associated engineering models are available in the [CAD](./CAD) directory.

## Kinematic Modelling

Mathematical models were developed to investigate the relationship between joint configurations and end-effector motion.

The kinematic development includes:

- Forward kinematics
- Inverse kinematics
- Joint-space modelling
- Cartesian-space positioning
- Workspace investigation
- Numerical simulation and visualization

The mathematical models and simulation programs were developed using **MATLAB** and **Python**.

<p align="center">
  <img src="Photos%20and%20Videos/Kinematics.png" width="45%">
</p>

The simulation files are available in the [Kinematics](./Kinematics) directory.

## Structural and Dynamic Analysis

Engineering simulations were conducted to support mechanical design decisions and evaluate the performance of the robotic manipulator.

### Finite Element Analysis — ANSYS

Structural simulations were used to investigate:

- Stress distribution
- Structural deformation
- Factor of safety
- Structural performance under loading conditions

<p align="center">
  <img src="CAD/Version 4/Link2_Skeleton-Static 1/Link2_Skeleton-Static%201-Stress-Stress1.jpg" width="75%">
</p>

### Multibody Dynamics — Simscape Multibody

Dynamic simulations were developed to investigate:

- Joint motion
- Actuator torque requirements
- Mechanical loading
- Dynamic behaviour of the manipulator

<p align="center">
  <img src="CAD/Version%203/MBD/New%20Torque%20Analysis%20For%20Mass%20reduction.jpg" width="75%">
</p>

The associated simulation models are maintained within the [CAD](./CAD) directory.

## Embedded Control System

The control architecture utilizes a Raspberry Pi and Arduino-based platform to coordinate high-level processing and low-level hardware control.

The control system development includes:

- Individual actuator testing
- Joint-level control
- Motion recording and playback
- Hardware communication
- Integrated robotic arm control
- High-level Python programming
- Low-level embedded programming

The [Control System](./Control%20System) directory contains the Arduino programs developed for individual subsystem testing and integrated operation, together with the Raspberry Pi Python programs.

## Computer Vision

A Python-based computer vision algorithm was developed to investigate colour-based object identification for robotic sorting applications.

The vision subsystem explores:

- Image acquisition
- Colour-based segmentation
- Object identification
- Colour classification
- Vision-assisted sorting logic

<p align="center">
  <img src="Photos%20and%20Videos/Screenshot%202026-12-05%20175635.png" width="75%">
</p>

The experimental vision algorithms are available in the [Vision](./Vision) directory.

## System Architecture

<p align="center">
  <img src="System%20architecture.jpeg" width="85%">
</p>

## Repository Structure

```text
ThumbE-Robotic-Arm/
│
├── CAD/
│   └── Design iterations and engineering simulations
│
├── Control System/
│   └── Arduino and Raspberry Pi programs
│
├── Kinematics/
│   └── MATLAB and Python kinematic simulations
│
├── Photos and Videos/
│   └── CAD renders, fabrication and prototype media
│
├── Reference/
│   └── Engineering references and documentation
│
├── Reports & Presentations/
│   └── Technical reports and project presentations
│
├── Sample Models/
│   └── Preliminary and reference models
│
├── Vision/
│   └── Experimental computer vision algorithms
│
├── System architecture.jpeg
├── Design flow map.jpeg
└── README.md
```

## Engineering Tools and Technologies

| Domain | Tools and Technologies |
| :--- | :--- |
| Mechanical Design | SOLIDWORKS |
| Structural Analysis | ANSYS Mechanical |
| Multibody Dynamics | MATLAB Simulink, Simscape Multibody |
| Kinematic Modelling | MATLAB, Python |
| High-Level Control | Raspberry Pi, Python |
| Low-Level Control | Arduino, C/C++ |
| Computer Vision | Python |
| Manufacturing | FDM 3D Printing |
| Version Control | Git, GitHub |

## Design Methodology

<p align="center">
  <img src="Design%20flow%20map.jpeg" width="85%">
</p>

The project follows an iterative mechatronic system design methodology, integrating requirements analysis, mathematical modelling, mechanical design, engineering simulation, fabrication, embedded programming and subsystem integration.

## Prototype Gallery

<p align="center">
  <img src="Photos%20and%20Videos/Screenshot%202026-12-05%20110555.png" width="55%">
  <img src="Photos%20and%20Videos/Prototype_02.jpeg" width="45%">
</p>

<p align="center">
  <i>ThumbE Mark IV — Physical Prototype</i>
</p>

## Academic Information

- **Module:** ME3261 — Mechatronic System Design
- **Department:** Department of Mechanical Engineering
- **Specialization:** Mechatronics Systems Engineering
- **University:** University of Moratuwa, Sri Lanka
- **Project Type:** Individual Engineering Design Project

## Author

**Thejasvenan T.**

Mechatronics Systems Engineering Undergraduate  
Department of Mechanical Engineering  
University of Moratuwa, Sri Lanka

[GitHub](https://github.com/Thejasvenan)

---

*ThumbE — From mathematical models to physical motion.*
