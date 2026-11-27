# Deep Learning-Based Dynamic Obstacle Avoidance for an Autonomous Ground Vehicle

This project is an AI-based autonomous ground vehicle (robot) designed to operate safely and efficiently in environments with heavy foot traffic,
such as hospitals. The robot perceives its surroundings with LIDAR and a camera, builds a map, plans its route, and avoids dynamic obstacles on the way to its destination.


### Project Objective
To help patients who have difficulty finding their way in hospitals reach the correct departments safely.
The patient follows the robot, while the robot moves along the correct route, avoids obstacles on its path,
and provides directions.


### System Architecture
The system consists of three main layers:
Layer	Components
1. Perception	Environment scanning with LIDAR LD14, visual perception with Raspberry Pi Camera Module 3
2. Decision Making	Obstacle recognition and motion prediction with CNN + LSTM, global path planning with A*, local obstacle avoidance with Bug2
4. Motion	Motor speed control with a PID algorithm, L298N motor driver and 2 DC motors

### Hardware
Component	Purpose
1. Raspberry Pi 4 Model B	SLAM processing and LIDAR data handling; high RAM capacity enabled real-time mapping
2. LIDAR LD14	360° environmental scanning and high point density for precise mapping
3. Raspberry Pi Camera Module 3	Wide-angle lens and HDR support for visual obstacle recognition
4. L298N Motor Driver + 2 DC Motors	Steering and motion control of the robot
5. 18650 Li-ion batteries + 10000 mAh power bank	Power supply for the motors and the processing boards


### Software
ROS Noetic: The entire system is built on a modular, node-based ROS architecture. Sensors, motors, and AI components are managed as separate nodes.
SLAM (GMapping): LIDAR data is processed with the GMapping algorithm to build a map in real time. Visualization is done in RViz.
Deep Learning (CNN + LSTM): The CNN recognizes obstacles from images, and the LSTM predicts the motion of moving obstacles. Camera data is processed with OpenCV.
Path Planning:
A* – Finds the shortest route in global planning.
Bug2 – Detects sudden obstacles on the path and navigates around them.
Motor Control: Motor speed regulation with a PID algorithm.


### Experimental Results
The A* and Bug2 algorithms were compared against the ideal (shortest) route:
Algorithm	Distance (cm)	Time (s)
A*	296	31
Bug2	335	52
Ideal (shortest)	255	15


### Issues and Limitations
Insufficient RAM on the Raspberry Pi 4B caused performance degradation during long-duration tests.
Li-ion battery runtime was limited to about 30 minutes.
The LIDAR occasionally returned `none` data, which delayed decision making.
The left and right DC motors behaved unevenly.




