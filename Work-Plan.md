> Marker positioning: minimum number necessary, minimum size, and placement
> Relative positioning area: a surface area positioned relative to female connection that makes it feasible for the arm to establish the connection from. The dimensions of the area will help with evaluating the accuracy of navigation system.

There are too many factors that, combining to each other, can change the tracking success rate, like tag `size`, `number` and `distribution`, ambient `illumination`, Camera `lens distortion`, `field of view`, `calibration`, target `pitch`, `yaw`, `roll`, `distance`, etc.

So the analysis is divided into 
  - Single tag tracking, as a function to yaw and distance.
  - Pose accuracy as a function of # of tags and camera region on screen.

> Male connection storage location: where should the male connection be located relative to the arm's base so that the gripper can reach, grab, lift, and put it back.

Not a problem for a 5 DOF manipulator.

> Locking force: confirm that the arm can generate enough force, at least in some configurations, to lock the two connections pieces into each other.

This is dependent on the connector design, roughness surface and initial alignment.
By changing the connector, camera or trajectory planner, the test would be unusable.

I'd suggest to have the robot push and pull a spring, while holding the connector, and record the deflection.


