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
Camera model | Mathematical description of the image mapping. The most common model is the central-projection model, in which the rays converge into the origin of the camera and intersect a projection plane.
Lens Field of View | 

## Camera Calibration

As discussed in Corke, Chapter 11.
> Camera calibration is the process of determining the camera’s intrinsic parameters and the extrinsic parameters with respect to the world coordinate system. Calibration techniques rely on sets of world points whose relative coordinates are known and whose corresponding image-plane coordinates are also known.


Camera modules are accompanied by a curved mirror or lens to collect more light into the camera sensor. Additionally, its curvature can expand the field of view. As a trade-off, 

The combination of camera sensor, lenses focal point and mount adjustment will create a special

### Intrinsic Parameters

The perspective transformation

### Extrinsic Parameters

## Tracking Algorithms

### Augmented Reality Alvar

## Control Schemes

## Camera Placement

## 