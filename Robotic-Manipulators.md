# Robotic Manipulators

The **Visual Servoing for Powegrid** algorithm uses two methods for controlling the manipulator: a visual feedback based and a position oriented. The first uses a robotic Jacobian and the second uses a direct solution of the kinematics equations.
So this section will describe the following topics:
  1. Listing of robotic terms;
  2. Representation of a serial robot;
  3. Forward Kinematics;
  4. Jacobian matrix calculation; 
  5. Inverse Kinematics.

## Nomenclature

Name | Symbol | Definition
--- | --- | ---
Serial Manipulator | - | Robot composed by links connected in series by joints
Base | - | Robot's static link
End-effector | - | Tool placed at the last link
Degree of freedom | DOF | Number of independent dimensions the end-effector can move
Workspace | - | Locus (area or volume) the end-effector can translate
Payload | - | Maximum weight supported on the end-effector. Usually described by a weight vs distance from the base curve
Pose | - | Vector describing the position and orientation of a body
Twist | - | Rate of change of the pose, containing linear and angular velocity in the base frame
Jacobian | J | Matrix containing the partial derivative of the jth Pose variable in respect to the ith joint angle
Forward Kinematics | FW | Calculation of the end-effector pose given the joint angles
Inverse Kinematics | IK | Calculation of the joint angles given a goal end-effector pose
Space Coordinates | - | End-effector pose representation independent of the robot kinematics

## Serial Robot Description

A serial manipulator can be seem as a tree structure as show in the following figure. Each link has its own physical properties, but also a parent and child link. This section will describe the description of a robot conformed by the [Unified Robot Description Format](http://wiki.ros.org/urdf) (URDF) since it's the one used through the code.

<img src="http://wiki.ros.org/urdf/Tutorials/Create%20your%20own%20urdf%20file?action=AttachFile&do=get&target=link.png" width="250">

Figure: Tree structure of a serial robot

The URDF is the standard ROS XML representation of all the elements of a robot, including kinematics, dynamics and sensors. Amongst all the properties, only the **link** and **joint** objects are required to build a kinematic model.

A **link** is a rigid body element that describes the *visual*, *colisional* and *inertial* properties of the robot. Its reference frame is coincident to the joint previous in the tree structure. None of the properties are relevant to the kinematic model, but all the pose frames are referred to the links, so the following description is enough:

```XML
<link name="link2"/>
```

The **joint** connects one link to another. It has the attributes *origin*, *parent/child link*, *axis* and *limits*. The origin contains the translation and rotation of the joint location in respect to the parent link, expressed in cartesian and (Z-Y-X) Euler notations, respectively. The axis is the vector on which the joint rotates, and this rotation is limited by angle bounds, velocity and torque effort according to the limits properties. The following XML segment exemplifies one joint definition: 

```XML
<joint name="q3" type="revolute">
  <parent link="link2"/>
  <child link="link3"/>
  <origin xyz="0 0 146e-3" rpy="0 0 0"/>
  <axis xyz="0 1 0"/>
  <limit lower="-1.57" upper="1.57" effort="10" velocity="10"/>
</joint>
```

Another type of joint is the *fixed* used to create rigid transforms. For instance, a camera and the male connector is rigidly attached to the end-effector and can be included in the URDF file.

Summarizing, in the most simple form, a kinematic description of a robot suffices the translation and rotation of a joint in respect to its reference link. By iteration, any link can be located by another.
Finally, the reader is advised to follow tutorials on how to write a URDF file available at [the URDF tutorial page](http://wiki.ros.org/urdf/Tutorials/Create%20your%20own%20urdf%20file). 

## Forward Kinematics

Given the robot description, one can calculate the transformation matrix of one link in respect to the previous one. The goal of FK is to represent the end-effector in respect to the base frame. A revision on 3D rotations are in order.

### Rotation and Translation in 3D Space

There are two challenges on 3D representation of bodies: rotation representation and compact translation and rotation operations in a single mathematical structure, for easy calculation. The most common used methods in robotics is Euler rotation representation and Transformation Matrix. These methods are used in separate cases, since the Transformation matrix uses its own rotation representation.

This document will not go into detailing fundamental topics, so the reader is encouraged to visit [Wolfram's Rotation Matrix](http://mathworld.wolfram.com/RotationMatrix.html) and [Wolfram's Euler Angle](http://mathworld.wolfram.com/EulerAngles.htm) great resources. But the main points and most common pitfalls is described next.

When working with rotation matrix, one can get confused about performing an active (body is rotating) or passive (reference frame is rotating) operations. So a good method is to only visualize named frames and use a single notation for all applications. For instance, `Rxy` is the rotation matrix that converts a vector written in the `y` frame to the `x` frame after a matrix multiplication:

`u_x = Rxy * u_y`

Then if `Rxy` is decomposed into three column vectors `{r1 r2 r3}`, one can derive the following equation after a block-wise matrix operation. Since `u_y[n]` is a scalar, both `ri` and `u_x` vectors have to be represented in the same frame. Therefore, the rotation matrix that converts to the frame X is composed by basis vectors of frame y, written in the frame X.

`u_x = r1*u_y[1] + r2*u_y[2] + r3*u_y[3]`

As for the compact form of rotation and translation, Transformation Matrix is usually used. It composed by the rotation matrix and a translation, padded by zeros and ones in the following fashion, in MATLAB format:

```MATLAB
T = [Rxy P1; 0 0 0 1];
U_x = T*[u_y; 1]; % augmented u_x, with a trailing 1
u_x = U_x(1:3);
```
The previous multiplication applies a frame rotation to vector `P2` and adds a offset of `P1` represented in the X frame. The block multiplication is decomposed into
`u_x = Rxy*P2 + P1*1`. Furthermore, since the Transformation matrix is just a reference change, consecutive operations is represented by two multiplied matrices like such: `T02 = T01*T12`

Finally, Euler angles can be extracted from the Transformation matrix using the formulas of Direct Cosine Matrix to Euler Angles. The following MATLAB script calculates the rotation matrix of a (Z-Y-X) Euler Operation.

```MATLAB
syms r1 r2 r3 real

R1 = @(q) [1 0 0; 0 cos(q) -sin(q); 0 sin(q) cos(q)];
R2 = @(q) [cos(q) 0 sin(q); 0 1 0; -sin(q) 0 cos(q)];
R3 = @(q) [cos(q) -sin(q) 0; sin(q) cos(q) 0; 0 0 1];

T = R3(r3) * R2(r2) * R1(r1)
``` 
![](img/tmat2euler.png)

Which can be extracted using
```
a1 = atan2(T(3,2), T(3,3)) % == r1
a2 = -asin(T(3,1))         % == r2
a3 = atan2(T(2,1), T(1,1)) % == r3
```
Different Euler notations results in different rotation matrix and inverse function. The MATLAB script can be modified to find the this relationship easily.

### Calculation of the End-Effector Pose

Based on the previous section, the method to calculate the end-effector pose is clear. The link `i` frame is easily represented by the link `i-1` frame given the robot description. For instance, using the example shown in the previous XML snippet, the MATLAB code for the transformation matrix is
```MATLAB
syms q3 real

R2 = @(q) [cos(q) 0 sin(q); 0 1 0; -sin(q) 0 cos(q)];

T23 = [R2(q3) [0 0 146e-3].'; 0 0 0 1]
```

Once all the intermediate transformation matrices are calculated and multiplied together, the extracted translation and rotation parameters relates the end-effector frame to the base frame - the FK problem is solved. 

But the pose matrix is a 4x4 matrix with dependent or constant elements. In order to simplify the IK problem ahead the selection of a minimal set of parameters is required. Those parameters are usually Cartesian position coordinates and Euler angles extracted from the pose matrix and are called **space coordinates**. The number of independent coordinates is equal or less than the robot DOF.

## Jacobian Matrix

The Jacobian is a mathematical operation beautifully described at [Wolfram's Jacobian](http://mathworld.wolfram.com/Jacobian.html). In the robotic sense, the Jacobian matrix is extracted from the Forward Kinematics and might have mainly tree variations: Jacobian in the inertial coordinate frame, Jacobian in the End-effector coordinate frame and the analytical Jacobian.  In all cases the Jacobian is the derivative of a spatial coordinate in respect to the joint angles.

The method used in the algorithm is the analytical Jacobian. The space coordinates are extracted from the end-effector transformation matrix as demonstrated in previous section. A common coordinate selection is the subset of Cartesian positions and Euler Angles, for its intuitiveness. Also, it is desired to have a square Jacobian matrix because the IK solution involves the matrix inversion.

For instance, the WidowX IK solution has showed to be stable with a selection of X, Y, Z Cartesian position and yaw (around Z), pitch (around Y) Z-Y-X coordinates. That selection of parameters is specially useful because it disregard the roll angle, the end-effector frame rotation around the forward axis, which is irrelevant to radial connector.

On the other hand. the standard robotic Jacobian is a 6xN matrix relating the end-effector Twist (linear and angular velocities) to the joint angle rates. It can be represented in the inertial frame or the end-effector frame. In this form the exact Jacobian can be calculated by an iterative fashion as shown by the equations bellow. But beware, the reference equations suppose a Denavit Hartenberg notion for the robot description.

![alt Angular velocity](https://upload.wikimedia.org/math/a/6/6/a66d675c058d7b0a522836dedd6aa7c8.png)

Next calculate the linear velocity using the angular velocity to account for the moving frame vector derivation correction:

![alt Linear velocity](http://www2.inf.fh-brs.de/~jthoma2s/FE2Report/img67.png)

TODO Check if Twist Jacobian can decrease the angles correlation.

## Inverse Kinematics

Most of the situation, the robot has a movement goal specified in spacial coordinates but only the joints coordinates can be manipulated. In a formal statement, *Inverse Kinematics solves the problem of adjusting the manipulator joint angles in order to drive the end-effector to a desired spacial coordinate*. And in mathematical terms, *Inverse Kinematics solves the nonlinear set of equations described by the Forward Kinematics*.

Suppose `S(Q) = [x,y,z,rx,ry,rz]` is a function of composed by the spatial coordinates `x`, y`, `z`, `rx`, `ry` and `rz`. Each of which is a function of all the joint angles `Q = [q1, q2, ... qN]`. If S0 is a desired pose in the spatial coordinates, an error function `E(Q)` is defined as

`E(Q) = S(Q) - S0`

with a zero at `Q0`, such that `S(Q0) = S0`. That is the solution for the IK problem.

This is the direct approach to solve the IK problem, but some problems might arise, namely, what is the value of the angle joints for the intermediate time points. That is a topic for the trajectory generation discussed in the last section. 

Another problem that might arise is that if a vision system is generating the goal positions, like in the case of the VSPG project, the initial target pose is usually inaccurate and it improves as the camera approaches the visual target. So another IK solution is using the **Resolved-Rate Motion Control**, which uses the inverted Jacobian to find the joint angle rates, rather than the final values. The reader is encouraged to read further in **Robotics,
Vision and Control by Peter Corke**.

### Trajectory Generation

For the VSPG project, the vision system estimate the pose of the female connector from afar.

The IK problem can be formulated as finding the joint is solved by numerically computing the joint angles for a desired end-effector coordinates. Numerical solvers like Python Scipy's **Optimization** package or MATLAB's **fsolve** function can be used in this stage.
        
If the robot has a mobility less than 6, only a subset of the equations can be solved. The selection of equations depends on the particularities of the robot construction.
        
Another interesting derivation of the Forward Kinematics Equations is the Jacobian matrix, that relates the rate of change of the end-effector coordinates and the joint angles. If $f_i$ is the $i_{th}$ end-effector coordinate and $q_j$ is the $j{th}$ joint angle, the Jacobian is calculated as
      

## Kinematics Description Implemented

### Trossen WidowX

### Lynxmotion AL5D Modified
This is a nice robot, do you wanna see it?

[Link](#inverse-kinematics)
