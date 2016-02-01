## Visual Servoing and Image Processing

As discussed in Corke, chapter 11
> The process of image formation, in an eye or in a camera, involves a projection of the 3-dimensional world onto a 2-dimensional surface. The depth information is lost and we can no longer tell from the image whether it is of a large object in the distance or a smaller closer object. This transformation from 3 to 2 dimensions is known as
perspective projection.

Visual servoing, tackles the inverse problem of image formation: it is interested in reconstruct the 3-dimensional coordinates from a set of 2-dimensional images and this is referred as object tracking. This section will describe specifically the AR Alvar algorithm.

Additionally, the coordinate reconstruction requires the intrinsic and extrinsic camera characteristics, both of which are estimated through a process of calibration. Calibration techniques rely on a set of known world image features.

The section concludes describing the control scheme for the visual servoing for powergrid project.

## Image Acquisition Properties

The following table describes the main image capture characteristics for object tracking algorithms:

Parameter | Description
--- | ---
Frames per Second (fps) | The rate at which the images are captured limits the relative speed between the eye and the target, similar to the relation between sampling frequency and Nyquist frequency. For a static target, it limits the hand speed, or, how fast the power connection can be made. This project uses 30 fps.
Exposure Time | Time the camera sensor is subjected to external light. For uncontrolled environments and for tracking algorithms that don't use hue, it can be set to automatic.
Image Resolution | Number of pixels in an image. A increase in resolution improves the visual detailing but comes with a cost of acquisition time and processing time. A resolution of 640x480 us currently used.
Camera model | Mathematical description of the image mapping. The most common model is the central-projection model, in which the rays converge on the camera's coordinate origin, intersecting a projection plane.
Angle of view (AOV) | Angular extension of a camera's capture. It's usually given as vertical, horizontal and diagonal angle of coverage.


## Camera Calibration

As discussed in Corke, Chapter 11.
> Camera calibration is the process of determining the camera’s intrinsic parameters and the extrinsic parameters with respect to the world coordinate system. Calibration techniques rely on sets of world points whose relative coordinates are known and whose corresponding image-plane coordinates are also known.

The calibration procedure results, numerically, in four variables: the projection, rectification, distortion and camera matrices. It is shown bellow:

![](img/camparams.png)

For 

Parameter | Description
--- | ---
P | pixel position in the 3-d world
p | mapped pixel in the image plane
f | lens focal point
p_w | vertical scaling
p_h | horizontal scaling
u_0 | pixel-space horizontal origin
v_0 | pixel-space vertical origin
K | camera matrix
P_0 | rectification matrix
T_c | projection matrix 

Also, the distortion is a pixel displacement due to lenses' imperfections. It can be modeled as a high order polynomial whole vertical and horizontal displacement depends on the distance from the image center. Like in

![](img/distortion.png)

In ROS, the [`camera_calibration`](http://wiki.ros.org/camera_calibration) package can calculate these parameters with the assistance of a moving checkerboard with known dimensions. It creates a `.ini` file with the following contents:
```
D =  [-0.33758562758914146, 0.11161239414304096, -0.00021819272592442094, -3.029195446330518e-05]
K =  [430.21554970319971, 0.0, 306.6913434743704, 0.0, 430.53169252696676, 227.22480030078816, 0.0, 0.0, 1.0]
R =  [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
P =  [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0]
# oST version 5.0 parameters


[image]

width
640

height
480

[narrow_stereo/left]

camera matrix
430.215550 0.000000 306.691343
0.000000 430.531693 227.224800
0.000000 0.000000 1.000000

distortion
-0.337586 0.111612 -0.000218 -0.000030 0.0000

rectification
1.000000 0.000000 0.000000
0.000000 1.000000 0.000000
0.000000 0.000000 1.000000

projection
1.000000 0.000000 0.000000 0.000000
0.000000 1.000000 0.000000 0.000000
0.000000 0.000000 1.000000 0.000000
```

In order for the ROS camera driver to use the calibration file, it needs to be converted into the `yml` format with the [`camera_calibration_parsers`](http://wiki.ros.org/camera_calibration_parsers) package. The command line usage is simply

`$ rosrun  camera_calibration_parsers convert  ost.ini cal.yml`

## Visual Servoing

The objective of visual servoing is to assist a mobile or manipulator robot motion using visual feedback. A particular algorithm will differ in the aspects: camera placement in respect to robot, image features based on and control law.

The common camera placements are the Eye-in-Hand and the Hand to Eye. In the first, the camera (eye) is attached to a robot link and has a first person view of the moving process. This method favors precision, since the tracking resolution increases as the robot approaches the target. On the other hand, it requires that a camera be attached to the robot. In the Hand to Eye approach, a camera or several cameras are fixed in a third person view.

The type of image feature extracted from the image capture defines if the algorithm is image-based (IBVS) or pose-based (PBVS). In the first, geometric features like points or lines are searched in the image and is compared to a nominal pattern, while the pose-based calculates the target pose in respect to the camera. The second approach is was chose in this project because it allows separating the computer vision algorithm from the visual servoing side.

Finally, the control law, that is, the equation that relates the reference error and the joint commands is tuned similarly as in a regular dynamic systems controls. For the pose-based method, the inverse of the analytical Jacobian matrix multiplied by a regularization factor is enough for a control law. The vector multiplying the matrix is the Cartesian coordinate errors and the output is the joints' rates. A classical control law, like Proportional Integral Derivative (PID) control can be applied for each of the joints.

## Tracking Algorithms

### Visual Servoing Platform

Visual Servoing Platform (ViSP) is package that wraps the ViSP library maintained by Lagadic. It currently offers marker, geometry-based and model-based tracking algorithms. Also, being a complete suite of Visual Servoing, it also contains camera calibration and control law capabilities.

The model based tracking requires a CAD description of the target as a VRML file. Two tracking initialization modes are available: user assisted and automatic. The first requires the user to initially identify keypoints to start the tracking. The automatic, on the other hand, requires an additional marker to recognize the initial pose.

Also, this library offers a module for *hand to eye calibration*, also know as extrinsic calibration. Once a rigid camera mount is designed, the fine estimation of the camera position in respect to the robot end-effector might improve the tracking performance.

An advantage of the ViSP is that it is available for several platforms, such as Ubuntu, Fedora, Raspberry Pi, Windows 7/8.1/10 and OSX.

### Augmented Reality Alvar

Alvar is another ROS wrap for an open source tracking algorithm. It is based on tags normally used for augmented reality applications. It currently offers the following main functionalities:
  - Generating AR tags of varying size, resolution and patterns;
  - Identify an track the pose of individual or bundle of tags, optionally using stereo vision for enhanced performance;

Tag bundles improves the robustness of the tracking against tag occlusion or lost of sight. Also, when multiple markers are in view, the Alvar algorithm can decrease the noise level on the main tag pose estimation. That was the reason for the adoption of this algorithm: a stable, automatic tracking and simple to use.

Alvar package has a node for bundle generation, in which the user can input the desired location of the tags for an image generation and description file generation. The image can be printed in a regular printer and glued in a flat surface, while the description file is used by the algorithm. This node can be launched as
  

