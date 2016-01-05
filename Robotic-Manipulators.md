This section describes two methods used to manipulate the robot: Jacobian based and 

##Overview

**Serial robotic manipulators** are systems designed to move a tool of interest (or end-effector) arbitrarily in space. And this system is a chain of segments connected through actuated joints, being generally revolute joints. The present section will define the kinematic description of a serial manipulator and explain a method to solve the inverse kinematics problem.

```Tex        
\begin{figure}[h]
\centering
\includegraphics[width=0.35\linewidth]{img/sample}
\caption{Coordinate frame definition on a serial manipulator}
\label{fig:robot}
\end{figure}
```
        
When selecting a robot to a certain task, three parameters are generally observed: the number of **degrees of freedom** (DOF), its **workspace** and the **maximum payload**. The DOF is the number of active joints there is in the kinematic chain. If all joints act the end-effector motion independently, the DOF is simply the number of end-effector mobility. The workspace, which is the space through which the tool can translate to. Finally, the payload is the maximum weight is can manipulate with the end-effector. It is usually represented as the weight at worst case scenario position or given as a curve with weight vs distance to the base.
        
The Inverse Kinematics (IK) Problem is the calculation of the joint angles to move the end-effector in a certain position and orientation. The basic process for this solution is

  * Define a coordinate frame $F_i$ in each robot segment;
  * Calculate the rotation matrix and translation from frame $F_i$ to frame $F_{i+1}$ as a function of joint angle $q_i$;
  * Represent the end-effector position and orientation in the base frame $F_0$;
  * Solve the nonlinear system of equations for the joint angles, given the end-effector coordinates.
        
##Forward Kinematics

For the kinematic description of the robot, this paper defines a vector defined in a coordinate frame $F_i$ as $^i\mbi{r}$, the orientation and translation of frame $F_i$ in respect to frame $F_j$ as $^j\mbi{R}_i$ and $^j\mbi{t}_i$, respectively. And the composition of both the translation and rotation as the 4D transformation matrix $^j\mbi{T}_i$ such that
        
        \begin{equation}
        ^j\mbi{r} =\ ^j\mbi{R}_i\ ^i\mbi{r} +\ ^j\mbi{t}_i
        \label{eq:rottrans}
        \end{equation}
        
Equation \ref{eq:rottrans} can be represented as a single matrix multiplication if the vector is augmented by a unitary element. 
        
        \begin{equation}
            \left( 
            \begin{array}{c}
                ^j\mbi{r} \\
                1
            \end{array} 
            \right)
            = \left(
            \begin{array}{c|c}
                ^j\mbi{R}_i & ^j\mbi{t}_i \\ \hline
                0\ 0\ 0 & 1
            \end{array}
            \right)
            \left(
            \begin{array}{c}
                ^i\mbi{r} \\
                1
            \end{array}
            \right)
        \end{equation}
        
        \begin{equation}
            ^j\overbar{\mbi{r}} =\ ^j\mbi{T}_i\ ^i\overbar{\mbi{r}}
        \end{equation}

For the kinematic representation of a $n$ DOF robot, it's convenient to define a coordinate frame $F_i$ to the axis of rotation of each of the $i^{th}$ joint, from the base to the end-effector. Therefore, a vector in the end-effector frame $F_n$ is represented on the base frame $F_0$ as

        \begin{align}
        ^j\overbar{\mbi{r}} & = (^0\mbi{T}_1\ ^1\mbi{T}_2\ ...\ ^{n-1}\mbi{T}_n)\ ^n\overbar{\mbi{r}} \\
        & =\ ^0\mbi{T}_n\ ^n\overbar{\mbi{r}}
        \end{align}
        
The matrix $^0\mbi{T}_n$ represents the pose of the end-effector in respect to the base frame as a function of the joint angles. If an Euler angle rotation of Z-Y-X $(\psi, \theta, \phi)$ is considered, the Cartesian position and orientation are extracted from the transformation matrix as
        
        \begin{align}
        x & =\ ^0\mbi{T}_n(1,4) \\
        y & =\ ^0\mbi{T}_n(2,4) \\
        z & =\ ^0\mbi{T}_n(3,4) \\
        \psi & = atan2(^0\mbi{T}_n(2,1), ^0\mbi{T}_n(1,1)) \\
        \theta & = asin(-^0\mbi{T}_n(3,1)) \\
        \phi & = atan2(^0\mbi{T}_n(3,2), ^0\mbi{T}_n(3,3))
        \end{align}

### Jacobian Matrix
The Jacobian Matrix is the 6xN matrix that relates the joint angle rates to the end-effector Twist in the base frame.

TODO Check how to calculate this 

Iteratively calculate the angular velocities (iterate through joints, not repetitions):

![alt Angular velocity](https://upload.wikimedia.org/math/a/6/6/a66d675c058d7b0a522836dedd6aa7c8.png)

Next calculate the linear velocity using the angular velocity to account for the moving frame vector derivation correction:

![alt Linear velocity](http://www2.inf.fh-brs.de/~jthoma2s/FE2Report/img67.png)



##Inverse Kinematics
  
Once the Forward Kinematics Equations are defined, the Inverse Kinematics Problem is solved by numerically computing the joint angles for a desired end-effector coordinates. Numerical solvers like Python Scipy's \textbf{Optimization} package or MATLAB's \textbf{fsolve} function can be used in this stage.
        
If the robot has a mobility less than 6, only a subset of the equations can be solved. The selection of equations depends on the particularities of the robot construction.
        
Another interesting derivation of the Forward Kinematics Equations is the Jacobian matrix, that relates the rate of change of the end-effector coordinates and the joint angles. If $f_i$ is the $i_{th}$ end-effector coordinate and $q_j$ is the $j_{th}$ joint angle, the Jacobian is calculated as
      
```Tex
        \begin{equation}
            \mathbf J = \frac{d\mathbf f}{d\mathbf q} =
            \begin{bmatrix}
            \dfrac{\partial \mathbf{f}}{\partial q_1} \cdots \dfrac{\partial \mathbf{f}}{\partial q_n} \end{bmatrix}
            = \begin{bmatrix}
            \dfrac{\partial f_1}{\partial q_1} \cdots \dfrac{\partial f_1}{\partial q_n}\\
            \vdots \ddots \vdots\\
            \dfrac{\partial f_m}{\partial q_1} \cdots \dfrac{\partial f_m}{\partial q_n} \end{bmatrix}
        \end{equation}
```

## Kinematics Description Implemented

### Trossen WidowX

### Lynxmotion AL5D Modified