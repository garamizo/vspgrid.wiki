## Introduction

> The mobile power-grid project envisions a swarm of autonomous robots being inserted into a natural disaster zone. This concept will create a new capability for power-grid deployment in applications such as reestablishing power after a disaster to accelerate search, rescue, and recovery efforts.

Visual Servoing for Power Grid aims at performing the electrical connections using a robotic manipulator and computer vision. The robot uses visual cues on the target load machine to drive a male connector into the machine's female connector.

This package uses the [AR Alvar](http://virtual.vtt.fi/virtual/proj2/multimedia/alvar/) Tracking library to recognize the female connector pose and currently employs the [Trossen Robotics WidowX](http://www.trossenrobotics.com/widowxrobotarm) robotic arm.

### Environment Description

The environment is composed of the manipulator driving a male connector and a machine to be powered. 

The manipulator is attached on top of a rover, so it is fair to assume the female connector can be approached until it is inside the robot workspace. This assumption is valid as long as the vision system can identify it from the extreme pose (distance and angulation). Additionally, even close-by, the powered machine might be at an angle in respect to the ground, so the manipulator should be able to connect at a certain angle and distance deviation from the optimal case.

This project employs custom-made power connectors, allowing high current and easy connection. It 

### Method

TODO Describe tracking algorithm, manipulator, control law

## Results

TODO Present statistics of demos, workspace

## Improvements

- [x] Replace AL5D manipulator for another with higher payload (date)
- [x] Decrease female connector weight (date)
- [x] Replace camera with lower distortion (date)
- [ ] Perform extrinsic calibration

