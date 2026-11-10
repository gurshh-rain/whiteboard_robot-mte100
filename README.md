# Whiteboard Robot (MTE100)

A VEX IQ Gen 2 robot designed to draw shapes and paths on a whiteboard. The project includes capabilities for drawing preset geometric shapes and executing dynamic paths derived from image data.

## Features

*   **Preset Shapes**: Ability to draw a square, circle, or triangle using calibrated movements.
*   **Dynamic Pathing**: Executes complex paths based on coordinate data. The robot translates pixel-based coordinates from image files into physical movement.
*   **Real-time Visualization**: The robot's brain screen displays the path it is currently drawing, providing visual feedback of the progress.
*   **Calibrated Navigation**: Uses an inertial sensor to ensure precise rotations and heading maintenance.

## Hardware Configuration

*   **Drivetrain**: 2-motor setup (Left: Port 7, Right: Port 10).
*   **Marker Motor**: Port 2. Lowers the marker until it stalls on the board, then holds it there with limited torque. It lifts between strokes.
*   **Sensors**:
    *   Inertial Sensor (Brain Internal)
    *   Bumper (Port 6)
    *   Optical Sensor (Port 9)

## How It Works

The robot operates in two primary modes selectable via the Brain's menu:

1.  **Preset Shapes**: The user selects a basic geometric shape, and the robot uses hard-coded distance and angle values to draw it.
2.  **Dynamic Mode**: The robot reads a series of points from `path_data.h` or `image_path_data.h` and follows them with a **pure pursuit** controller:
    *   Odometry tracks the robot's position from the drive encoders plus the inertial heading.
    *   Each loop, the robot steers toward a "lookahead" point `LOOKAHEAD_CM` ahead on the path, setting left/right wheel speeds from the arc curvature.
    *   Each stroke is split at sharp corners (`CORNER_ANGLE_DEG`). At each one the robot stops and turns in place, so corners stay sharp instead of getting rounded off.
    *   Set `USE_PURE_PURSUIT = false` in `main.cpp` to fall back to the old turn-then-drive-straight point-to-point mode.
    *   Measure your robot's `TRACK_WIDTH_CM` (distance between the wheels) for best results.

## Project Structure

*   `src/main.cpp`: Main control logic and movement functions.
*   `src/path_data.h` & `src/image_path_data.h`: Header files containing the coordinate arrays for drawing.
*   `include/vex.h`: VEX library configurations.
*   `cvt_image.py` & `drawing_window.py`: Python utilities for processing images into robot-readable path data.
