# Whiteboard Robot (MTE100)

A VEX IQ Gen 2 robot designed to draw shapes and paths on a whiteboard. The project includes capabilities for drawing preset geometric shapes and executing dynamic paths derived from image data.

## Features

*   **Preset Shapes**: Ability to draw a square, circle, or triangle using calibrated movements.
*   **Dynamic Pathing**: Executes complex paths based on coordinate data. The robot translates pixel-based coordinates from image files into physical movement.
*   **Real-time Visualization**: The robot's brain screen displays the path it is currently drawing, providing visual feedback of the progress.
*   **Calibrated Navigation**: Uses an inertial sensor to ensure precise rotations and heading maintenance.

## Hardware Configuration

*   **Drivetrain**: 2-motor setup (Left: Port 1, Right: Port 6).
*   **Sensors**:
    *   Inertial Sensor (Brain Internal)
    *   TouchLED (Port 2)
    *   Optical Sensor (Port 3)
    *   Distance Sensor (Port 7)
    *   Bumper (Port 8)

## How It Works

The robot operates in two primary modes selectable via the Brain's menu:

1.  **Preset Shapes**: The user selects a basic geometric shape, and the robot uses hard-coded distance and angle values to draw it.
2.  **Dynamic Mode**: The robot reads a series of points from `path_data.h` or `image_path_data.h`. It calculates the distance and angle between sequential points using `atan2` and `sqrt`, then executes the movement.

## Project Structure

*   `src/main.cpp`: Main control logic and movement functions.
*   `src/path_data.h` & `src/image_path_data.h`: Header files containing the coordinate arrays for drawing.
*   `include/vex.h`: VEX library configurations.
*   `cvt_image.py` & `drawing_window.py`: Python utilities for processing images into robot-readable path data.
