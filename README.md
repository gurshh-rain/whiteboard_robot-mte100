# Whiteboard Robot (MTE100)

A VEX IQ Gen 2 robot designed to draw shapes and paths on a whiteboard. The project includes capabilities for drawing preset geometric shapes and executing dynamic paths derived from image data.

## Features

*   **Preset Shapes**: Ability to draw a square, circle, or triangle using calibrated movements.
*   **Dynamic Pathing**: Executes complex paths based on coordinate data. The robot translates pixel-based coordinates from image files into physical movement.
*   **Real-time Visualization**: The robot's brain screen displays the path it is currently drawing, providing visual feedback of the progress.
*   **Fixed-axis navigation**: The robot translates without commanding turns. Its encoder-based position estimate assumes the chassis does not twist or slip.

## Hardware Configuration

*   **H-drive**: Left motor on port 7, mirrored right motor on port 6 (reversed in software), sideways motor on port 9.
*   **Marker motor**: Port 5. Start with the marker raised; the motor lowers it for drawing and retracts it between strokes.
*   **Sensors**: The optical (8) and distance (12) sensors are configured but not used for navigation.

## How It Works

The robot operates in two primary modes selectable via the Brain's menu:

1.  **Preset Shapes**: The user selects a square, circle, or triangle. Each side or arc segment is a forward/sideways displacement.
2.  **Dynamic Mode**: The robot reads a series of points from `path_data.h` or `image_path_data.h`:
    *   Place the marker at the first path point. Align forward travel with increasing image x and sideways travel with increasing image y.
    *   The average of the two forward encoder displacements updates x; the sideways encoder updates y. Tune `DEGREES_PER_CM` and `HORIZONTAL_DEGREES_PER_CM` separately against measured travel.
    *   Drawn mode visits the scaled points in order to preserve small details. Image mode uses a lookahead point and stops at sharp corners; set `USE_PURE_PURSUIT = false` to visit each image point instead.
    *   Set `WHITEBOARD_WIDTH` and `WHITEBOARD_HEIGHT` in centimetres to the usable drawing area before running a large image. At the default unscaled size, the supplied image spans roughly 208 x 185 cm. There is no automatic edge detection.

## Project Structure

*   `src/main.cpp`: Main control logic and movement functions.
*   `src/path_data.h` & `src/image_path_data.h`: Header files containing the coordinate arrays for drawing.
*   `include/vex.h`: VEX library configurations.
*   `cvt_image.py` & `drawing_window.py`: Python utilities for processing images into robot-readable path data.
