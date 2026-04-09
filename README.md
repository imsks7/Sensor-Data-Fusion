# Sensor Data Fusion for Navigation using Kalman Filter

## Overview
This project focuses on developing a real-time sensor fusion system by integrating IMU and GPS data using Kalman filtering. The goal is to improve navigation accuracy and reduce positional drift in dynamic environments.

## Objective
- Fuse IMU and GNSS (GPS) data for accurate navigation
- Estimate position, velocity, and orientation in real time
- Reduce noise and drift using Kalman filtering techniques

## System Components
- IMU Sensor (IKS01A2) – acceleration and angular velocity
- GNSS Module (EVB GNSS1A1) – position and navigation data
- Microcontroller (Nucleo-F401RE) – data acquisition and processing :contentReference[oaicite:1]{index=1}  

## Tools & Technologies
- MATLAB  
- Sensor Fusion Toolbox  
- Kalman Filtering (INS-GNSS fusion)  
- Serial Communication  

## Methodology

### Data Acquisition
- Collected real-time IMU and GNSS data via serial communication  
- Sampling rate: **100 Hz**  
- Total samples: **60,000** :contentReference[oaicite:2]{index=2}  

### Preprocessing
- Converted raw sensor data into physical units  
- Removed noise and ensured data consistency  
- Initialized accelerometer, gyroscope, and time arrays  

### Sensor Fusion
- Implemented **INS-GNSS fusion** using Kalman Filter  
- Used `insfilterNonholonomic` model in MATLAB  
- Initialized state vector with position, velocity, and orientation  

### Navigation Estimation
- Estimated:
  - Position (latitude, longitude, altitude)  
  - Velocity (x, y, z)  
  - Orientation (roll, pitch, yaw)  
- Used NED (North-East-Down) coordinate system  

### Data Integration
- IMU data used for continuous estimation  
- GNSS data used for correction and drift reduction  
- Noise parameters tuned for stability and accuracy  

## Results
- Significant reduction in positional drift  
- Improved stability of velocity and position estimates  
- Initial fluctuations stabilized over time during navigation :contentReference[oaicite:3]{index=3}  

## Key Features
- Real-time sensor fusion system  
- Kalman filter-based state estimation  
- Integration of multiple sensors for robust navigation  
- Scalable for autonomous vehicle applications  

## Applications
- Autonomous vehicles  
- Robotics navigation systems  
- Drone positioning and tracking  
- Intelligent transportation systems  

## Future Work
- Integration with real-time control systems  
- Implementation in embedded systems  
- Fusion with additional sensors (LiDAR, Camera)  

## Author
Sudip Kishan Sarker  
MSc Autonomous Vehicle Engineering  
University of Naples Federico II
