# Overview

`turtlelib` is a C++ library that provides basic functionality for this 
2D robotics SLAM project. It includes utilities for angle handling, 2D geometry,
rigid body transformations, twists, and a simple SVG-based visualization. It also models a differential drive robot and provides an implementation of EKF - SLAM filter that is used by other ros packages in this project. 

## Header Files

### `angle.hpp`

Provides basic utility functions for working with angles and floating-point comparisons.

Key Features:
- `almost_equal`: floating-point comparison using an absolute tolerance.
- `deg2rad` / `rad2deg`:conversions between degrees and radians.
- `normalize_angle`: wraps angles into the range (-pi, pi]

### `geometry2d.hpp` 

Defines basic 2D geometric pterms. 

Key features:
- `Point2D` and `Vector2D` structs to encode basic 2D geometry
- Arithmetic operators for points and vectors:
    - subtracting two points gives a vector
    - adding a point to vector gives a new vector
- Stream input/output operators for points and vectors.
- Vector normalization.
- Custom `std::formatter` specializations for `Point2D` and `Vector2D` 
to print out points and vectors. 


### `se2d.hpp`

Implements 2D rigid body transformations and twists in SE(2)

Key features:
- `Twist2D`: represents v_x, v_y, and rotation about z axis.
- `Transform2D`: 2D rigid body transformation. 
- Supports:
  - Applying transforms to points, vectors, and twists
  - Inverting transformations
  - Composing transformations
- Stream input operators for reading transforms and twists from user input
- Custom `std::formatter` specializations for `Transform2D` and `Twist2D` with unit handling
to print out twists and transformations

### `svg.hpp`

SVG visualization utility

Key features:
- `SVG` class for building an SVG document programmatically.

- Possible objects this class can draw:
  - Points
  - Vectors (as arrows)
  - Coordinate frames

This header is useful for visual debugging of 2D transformations. 

### `diff_drive.hpp`

Models a differential drive robot with two wheels.

Key Features
- store robot position and wheel position
- compute inverse kinematics given an input twist
- compute forward kinematics given a new wheel position
- this class is used extensively in the nuturtle_control pkg
- docs/Kinematics.pdf derives the formulas and equations implemented in the class

### `ekf.hpp`

Implements and EKF-SLAM Filter for a differential drive robot. It also implements data association for measurements without a known id (set to -1). 

Key Features
- predict() computes a single step based on a given robot twist
- update() incorporates the sensor measurement from a landmark for prediction. It creates a new landmark if it has not previously seen this landmark. 
- associate_measurement() determines whether an existing measurement came from an existing landmark or if it corresponds to a new measurement.

Key Assumptions
- Assumes a differential drive robot
- Assumes 2d slam problem (robot state is [x,y,theta])
- Assumes range and bearing sensor 
- Assumes maximum total number of landmarks (the actual number can be smaller, but the total number of landmarks should not exceed this)

### `circle_detection.hpp`

Implements circle detection for a 2d lidar sensor. 

Key Features
- cluster() seperates the lidar data into discrete clusters (which are detected objects in the world)
- classify_circle() determines whether a given cluster is a circle
- fit_circle() fits each cluster to a circle an returns the center and radius for the circle

## Usage

Standard include tags are used to add these header files to cpp programs

```cpp
#include "turtlelib/angle.hpp"
#include "turtlelib/geometry2d.hpp"
#include "turtlelib/se2d.hpp"
#include "turtlelib/diff_drive.hpp"
#include "turtlelib/ekf.hpp"
#include "turtlelib/circle_detection.hpp"
