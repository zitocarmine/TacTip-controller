# TacTip Controller: AI-Driven Hybrid Grasp Stabilization

This repository contains a simulated environment for robotic grasp stabilization, implementing a bio-inspired control architecture for the BarrettHand BH8-280 end-effector. The project leverages a phenomenological model of the TacTip biomimetic optical tactile sensor to detect and prevent object slippage in real-time.

---

## Project Overview
The primary objective of this study is to maintain a stable grasp in the presence of external tangential disturbances. The system emulates the mechanical behavior of the human fingertip, utilizing optical tracking of internal ridges (pins) to detect Incipient Slip (micro-movements) before a Gross Slip (total loss of the object) occurs.

### System Components:
* **Support Vector Machine (SVM) Classifier**: Serves as a high-level supervisor to categorize the grasp state into three distinct classes: Stable, Incipient Slip, and Gross Slip.
* **Proportional-Integral (PI) Controller**: Dynamically modulates motor forces based on tactile feedback to restore the safety margin.
* **Digital Signal Processing (DSP) Module**: Filters raw sensor data and extracts temporal features, such as Tactile Flow, to distinguish between static loads and active slipping events.

---

## Technical Methodology

### 1. Phenomenological Sensor Model
The system abstracts the deformation of a soft elastomeric skin into four synthetic features:
* **F1 (Peripheral Displacement)**: Measures strain at the outer edges of the sensor dome.
* **F2 (Central Displacement)**: Measures markers at the center of the contact area.
* **F3 (Pin Divergence)**: The absolute difference between F1 and F2, representing net skin stretch.
* **F4 (Tactile Flow)**: The rate of change of divergence, emulating the velocity of the skin stretch.

### 2. Hybrid Control Architecture
The stabilization strategy is governed by a state-dependent control law:
* **Stable State**: Implements a controlled force relaxation (leakage) to optimize energy efficiency and prevent excessive object compression.
* **Incipient Slip State**: Engages the PI controller to increase grip force proportionally to the detected instability.
* **Gross Slip State**: Triggers an emergency constant force increment to immediately counteract object acceleration and prevent grasp failure.

---

## Repository Structure
The project is organized as follows:

```text
.
├── progetto_carmine_zito.m    # Main MATLAB simulation script (SVM training + Control Loop)
├── report_carmine_zito.pdf    # Detailed academic report on methodology and results
└── README.md                  # Project documentation
