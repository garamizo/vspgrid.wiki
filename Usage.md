TODO 

## Minimal Setup

## Test Vision System

## Test Manipulator

TODO List initial installation like ROS, packages, tools etc

# Installation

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

Once the `link5` to `camera` rigid transform is found, update the [WidowX URDF file](urdf/widowx2.urdf).

```xml
  <joint name="to_cam" type="fixed">
    <parent link="link5"/>
    <child link="cam"/>
    <origin xyz="-8e-2 0 2.5e-2" rpy="0.7854 0 -1.5708"/>
  </joint>
```

## Manipulator Configuration

The manipulator configuration involves its kinematics description in a URDF file

### Kinematics Description

### Hardware Interface

## Environment Configuration

### Female Connector's Tag Description

