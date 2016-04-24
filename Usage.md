# Usage

## Quickstart

  - Connect the camera and Arbotix controller to the computer;
  - Power the Arbotix controller to the energy supply provided;
  - Place the female connector in the reach of the manipulator;
  - Launch `roslaunch vspgrid connect.launch`.

The manipulator will scan the vicinity for the female connector and proceed to perform the connection once its found.

## Test Vision System

The vision system can be tested independently from the manipulator launching

```bash
roslaunch vspgrid init_vision.launch
```

Rviz will display the rectified camera view, overlayed with the female connector origin and AR tag marker locations. Move the camera around the scene and check if the connector origin and tags behave correctly.

## Test Manipulator

Initialize the manipulator controller with a launch file

```bash
roslaunch vspgrid init_manip.launch
```

The robot can be controlled on a python terminal as

```bash
roscd vspgrid src # go to the source file location
python
from widowx import *
r = VisualRobot(sim=False)
r.move([0.3, 0, 0.2, 0, 0])
r.scan('fconn')
r.visual_move('fconn')
```

To visualize the kinematics solution and not use the robot itself (to avoid robot collision), the argument to `VisualRobot` should be `True`.

Additionally, the functions `VisualRobot.scan(target)` and `VisualRobot.visual_move(target)` can also be used. In that case, a `tf` object named `target` should exist. It can be created using a `static_transform_publisher` node (for simulation) or launching the vision system.

# Installation

This section describes the initial installation of the package. It should be executed only once on a new computer.

```bash
# kinematics
sudo apt-get install ros-indigo-urdfdom-py
cd ~/catkin_ws/src
git clone https://github.com/gt-ros-pkg/hrl-kdl.git
cd ~/catkin_ws
catkin_make

# widowX interface
cd ~/catkin_ws/src
git clone https://github.com/vanadiumlabs/arbotix_ros.git
cd ~/catkin_ws
catkin_make

# vision
sudo apt-get install ros-indigo-ar-track-alvar
sudo apt-get install python-numpy python-scipy python-matplotlib ipython ipython-notebook python-pandas python-sympy python-nose
cd ~/catkin_ws/src
git clone https://github.com/bosch-ros-pkg/usb_cam.git
cd ~/catkin_ws
catkin_make

# # old kinematics
# git clone -b kdl_parser_py https://github.com/ros/robot_model.git
# git clone https://github.com/ros/urdfdom.git
# wget https://raw.github.com/ros-gbp/urdfdom-release/debian/indigo/trusty/urdfdom/package.xml
# devel_prefix=$(cd $(catkin_find --first-only)/.. && pwd)
# cd ../urdf_parser_py
# python setup.py install --install-layout deb --prefix $devel_prefix
# cd ~/catkin_ws
# catkin_make
```

# Configuration

This section describes how to update the configuration files. It should be performed when a hardware component is modified, such as the camera, camera mount, female connector or its markers, manipulator or its connector.

## Vision Configuration

### Intrinsic Calibration

In case of a new camera sensor of lenses, the vision system should be calibrated. This section summarizes the [monocular camera calibration tutorial](http://wiki.ros.org/camera_calibration/Tutorials/MonocularCalibration).

```bash
roscd vspgrid/calib
roslaunch vspgrid open_cam.launch && rosrun camera_calibration cameracalibrator.py --size 11x9 --square 0.02 image:=/usb_cam/image_raw camera:=/usb_cam
```

A user interface will pop up with the camera view and colored dots overlaying the checkerboard intersections. If the dots are not showing, the calibrator can't recognize the board. Make sure the board is fully visible and not at extreme angles.

Move the board at all view locations, tilting, approaching and distancing until all the `X`, `Y`, `Size` and `Skew` bar are high. Once the `Calibrate` button is enabled, press it and the calibration calculations will start. The screen will go dark and the program will halt from 5 to 10 minutes.

Copy the calibration program output to a `.ini` file and convert it to a `.yml` as

```bash
# copy the calibration data on screen to cam120.ini
rosrun camera_calibration_parsers convert cam120.ini cam120.yml
```

### Extrinsic Calibration

TODO Design a rigid camera mount, otherwise, this step is irrelevant.

Once the `link5` to `cam` rigid transform is found, update the urdf/widowx2.urdf.

```xml
  <joint name="to_cam" type="fixed">
    <parent link="link5"/>
    <child link="cam"/>
    <origin xyz="-8e-2 0 2.5e-2" rpy="0.7854 0 -1.5708"/>
  </joint>
```

TODO Adaptive extrinsic calibration. Suppose the target is static and minimize the target displacement, solving for end-effector to camera transformation. Use sequential least square, Kalman Filter, or online learning.

## Manipulator Configuration

The manipulator configuration involves its kinematics description in a URDF file and the YAML hardware interface description.

### Kinematics Description

The urdf/widowx2.urdf contains the relationship between the robot links as a function of the joint angles. If the robot is replaced or modified, the urdf file should be updated, but three links should always exist: **base**, **cam** and **mconn**.

This [tutorial](http://wiki.ros.org/urdf/Tutorials/Create%20your%20own%20urdf%20file) demonstrates how to define a URDF file.

### Hardware Interface

The file config/dynnet.yaml defines communication protocol to the dynamixel network and the low-level characteristics of the servo-motors, such as neutral position, bound angles and maximum speeds.

The [Arbotix ROS package](http://wiki.ros.org/arbotix_python) section *Configuration* defines the configuration specifications.

## Environment Configuration

### Female Connector Pose

The identification of the female connector is defined by the bundle file description, that relates the tags in respect to each other, and the female connector description, that relates the female connector itself to the main tag.

The bundle description can be written from scratch by manually measuring the tags' distances or, preferably, automatically generated on the tag bundle creation process. 

```bash
roslaunch ar_track_alvar pr2_train.launch
```

The main tag to female connector transform is defined in another URDF file, urdf/sink.urdf. The main tag is the first defined in the bundle description file.
