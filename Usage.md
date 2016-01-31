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

### Intrisic Calibration
```bash
roscd vspgrid/calib
rosrun camera_calibration cameracalibrator.py --size 11x7 --square 0.02 image:=/usb_cam/image_raw camera:=/usb_cam
# copy the calibration data on screen to cam120.ini
rosrun camera_calibration_parsers convert cam120.ini cam120.yml
```

### Extrinsic Calibration

## Manipulator Configuration

### Kinematics Description

### Hardware Interface

## Environment Configuration

### Female Connector's Tag Description

