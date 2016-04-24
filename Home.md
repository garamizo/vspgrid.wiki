## Introduction

> The mobile power-grid project envisions a swarm of autonomous robots being inserted into a natural disaster zone. This concept will create a new capability for power-grid deployment in applications such as reestablishing power after a disaster to accelerate search, rescue, and recovery efforts.

Visual Servoing for Power Grid aims at performing the electrical connections using a robotic manipulator and computer vision. The robot uses visual cues on the target load machine to drive a male connector into the machine's female connector.

This package uses the [AR Alvar](http://virtual.vtt.fi/virtual/proj2/multimedia/alvar/) Tracking library to recognize the female connector pose and currently employs the [Trossen Robotics WidowX](http://www.trossenrobotics.com/widowxrobotarm) robotic arm.

### Environment Description

The environment is composed of the manipulator driving a male power connector and a load machine containing the female power connector. A camera is attached to the last link of the manipulator, in a eye-to-hand visual servoing fashion. The load machine is accompanied by visual markers for the visual detection.

The manipulator is attached on top of a wheeled vehicle that get in the reach of the load machine. The visual tracking algorithm is best for nearby applications, so there's an assumption the robot is fed with approximate location of the load machine.

## TODO List

- [ ] Extrinsic calibration
- [ ] Verify the IK solver error
- [ ] Impedance control

# Possible Hardware Improvements

- [ ] More rigid camera attachment
- [ ] Use stereo vision for better visual tracking (eg. Leap Motion)
