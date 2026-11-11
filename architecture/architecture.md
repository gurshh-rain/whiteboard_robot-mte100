# System Architecture

## Current Architecture Map

```mermaid
graph TD
    subgraph External_Tools [Path Generation Tools]
        PY_IMG[cvt_image.py] -->|Gray/Blur| CANNY[Canny Edge Detection]
        CANNY -->|Find Contours| FILT[ArcLength Filtering > 500px]
        FILT -->|approxPolyDP| SMOOTH[Weighted Smoothing Filter]
        SMOOTH -->|Export Structs| PATH_H[src/path_data.h / src/image_path_data.h]
        PY_WIN[drawing_window.py] -->|Visualizes/Edits| PATH_H
    end

    subgraph Hardware_Layer [Physical Robot / VEX IQ Gen 2]
        L_MOT[Left Motor - Port 7]
        R_MOT[Right Motor - Port 10]
        M_MOT[Marker Motor - Port 2]
        SENS_I[Inertial Sensor - Brain Internal]
        SENS_O[Optical Sensor - Port 9]
        SENS_B[Bumper - Port 6]
        SCREEN[Brain Screen]
    end

    subgraph Logic_Control [Main Control Flow]
        MAIN[main function] --> CALIB[calibrateDrivetrain]
        MAIN --> MENU[printModeMenu]
        
        MENU -->|Selection: Preset| SHAPE_SEL[displayShapes]
        MENU -->|Selection: Dynamic| DYN_PATH[dynamicPath / imagePath]
    end

    subgraph Preset_Logic [Preset Shape Execution]
        SHAPE_SEL --> PRESET_EXEC[path_pre_shape]
        PRESET_EXEC --> SQ[drawSquare]
        PRESET_EXEC --> CI[drawCircle]
        PRESET_EXEC --> TR[drawTriangle]
        SQ & CI & TR --> MOTOR_CTRL
    end

    subgraph Dynamic_Logic [Coordinate & Movement Logic]
        DYN_PATH --> SCALE[Dynamic Screen Scaling]
        SCALE -->|Pre-draws Grey Path| SCREEN
        
        SCALE --> COORD_PROC[Coordinate Processing]
        
        subgraph COORD_DETAILS [Math Engine]
            COORD_PROC --> DIST_CALC[Distance: sqrt dx^2 + dy^2]
            COORD_PROC --> HDG_CALC[Heading: atan2 dy, dx]
            HDG_CALC --> SHORT_TURN[Shortest Path: TurnAngle +/- 360]
        end
        
        DIST_CALC -->|Pixels * 0.1 * 18deg| DRIVE_SEG[drivePathSegment]
        SHORT_TURN -->|Target Angle| ROT_ROB[rotateRobot]
        
        DRIVE_SEG -->|Post-Segment Draw| SCREEN
        ROT_ROB --> MOTOR_CTRL
        DRIVE_SEG --> MOTOR_CTRL
    end

    subgraph Hardware_Interface [Actuation & Feedback]
        MOTOR_CTRL[DriveMotors / motor_group] --> L_MOT
        MOTOR_CTRL --> R_MOT
        
        ROT_ROB -->|PID-like correction| SENS_I
        DRIVE_SEG -->|Encoder Feedback| L_MOT
        SENS_I -->|Current Heading| ROT_ROB
    end

    %% Data Flow
    PATH_H -->|Provides Coordinates| DYN_PATH
    
    style External_Tools fill:#f9f,stroke:#333,stroke-width:2px
    style Hardware_Layer fill:#ccf,stroke:#333,stroke-width:2px
    style Logic_Control fill:#cfc,stroke:#333,stroke-width:2px
    style Dynamic_Logic fill:#fff4dd,stroke:#d4a017,stroke-width:2px
    style Preset_Logic fill:#e1f5fe,stroke:#01579b,stroke-width:2px
    style Hardware_Interface fill:#f1f8e9,stroke:#33691e,stroke-width:2px
```

## Sensor Integration Suggestions

The robot currently has several sensors configured in `main.cpp` that are underutilized. Here are four ways to integrate them to make the system more robust and "intelligent":

### 1. Optical Sensor (Color/Light Detection)
*   **Automatic Start/Stop**: Program the robot to start drawing only when it detects a specific color (e.g., a green "Start" square) on the whiteboard.
*   **Border Detection**: If the robot detects the white of the board transitioning to a different color (the frame of the board), it can trigger an emergency stop to prevent it from driving off the edge.

### 2. Distance Sensor (Proximity Detection)
*   **Collision Avoidance**: Implement a "Safety Bubble." If the distance sensor detects an object (like a human hand or a marker) within 10cm, the robot should pause all movement and wait for the path to clear.
*   **Board Calibration**: Use the sensor to detect the exact distance to the whiteboard to ensure the robot is perfectly aligned before starting the first stroke.

### 3. Bumper Sensor (Tactile Feedback)
*   **Physical Home Positioning**: Instead of relying solely on encoders for the start position, the robot can drive backward until the bumper is pressed against a wall or block, establishing a guaranteed $(0,0)$ coordinate.
*   **User Interaction**: Use the bumper as a "Cancel" button. If a user bumps the robot during a dynamic path, it can immediately stop and return to the mode menu.

### 4. Inertial Sensor (Advanced Stabilization)
*   **Drift Compensation**: Currently used for turns, but it can be used during *straight* lines. If the inertial sensor detects a heading change while `drivePathSegment` is running (meaning the robot is veering left or right), the software can automatically apply a corrective power offset to the motors to keep the line straight.
*   **Tilt Detection**: Detect if the robot has been tipped over or is sliding, triggering a safety shutdown of the motors to prevent gear damage.

### Special Feature: "Lift-and-Resume" Capability
It is possible to implement a system that detects when the robot is lifted off the whiteboard and pauses execution until it is replaced.

*   **Mechanism**: Use the **Optical Sensor** to monitor surface reflection.
*   **Logic**: 
    *   **Detection**: While drawing, the robot continuously monitors the light intensity. A sudden drop in reflected light indicates the robot has been lifted.
    *   **Pause**: The robot immediately halts all motor movement and enters a "Waiting" state.
    *   **Recovery**: The system monitors the sensor until the reflected light returns to "whiteboard" levels.
    *   **Resume**: Once contact is re-established, the robot resumes the current path segment from the exact coordinate where it was interrupted.

## `main.cpp` Functions in Simple Terms

### Marker functions

- **`lowerMarker()`**: Runs the marker motor downward at low speed. It checks whether the motor has stopped moving, which means the marker has touched the drawing surface, and then stops the motor.
- **`liftMarker()`**: Runs the marker motor backward until the marker has lifted by the configured number of degrees, then stops the motor.

### Basic movement functions

- **`rotateRobot(angle, speed)`**: Turns the robot by a requested number of degrees. A positive angle turns one way and a negative angle turns the other way. The inertial sensor is used to stop close to the requested angle.
- **`drivePathSegment(targetDegrees)`**: Drives both wheels forward until the left motor has rotated by the requested amount. It slows down near the end of the movement.

### Position and angle functions

- **`resetOdometry(x, y, heading)`**: Sets the robot's believed starting position and direction. It also records the current wheel positions so later movement can be measured.
- **`updateOdometry()`**: Estimates the robot's new position using the distance travelled by both wheels and the direction reported by the inertial sensor.
- **`wrapAngle(angle)`**: Changes an angle so it stays between -180 and 180 degrees. This helps the robot choose the shorter direction when turning.
- **`headingErrorTo(x, y)`**: Calculates how many degrees the robot must turn to face a target point.

### Pure-pursuit functions

- **`findLookahead(xs, ys, count, progress, lookX, lookY)`**: Finds a point farther ahead on the path for the robot to chase. It imagines a circle around the robot and finds where that circle crosses the path.
- **`followSubpath(xs, ys, count)`**: Follows one smooth section of a path. It repeatedly finds a lookahead point, calculates how sharply to turn, and gives the left and right motors different speeds.
- **`cornerAngle(xs, ys, i)`**: Measures how sharp the path turns at one point. It is used to decide whether the robot can drive smoothly through the point or should stop and pivot.
- **`purePursuitPath(path, count)`**: Draws a complete path using pure pursuit. It groups points by stroke, lifts the marker while travelling between strokes, lowers it while drawing, and splits strokes at sharp corners.

### Alternative path functions

- **`pointToPointPath(path, count)`**: Follows the path using the simpler turn-then-drive method. The robot turns toward each new point and then drives straight to it.
- **`runPath(path, count)`**: Chooses whether to use pure pursuit or point-to-point movement based on `USE_PURE_PURSUIT`, then runs the selected controller.
- **`dynamicPath()`**: Sends `ROBOT_PATH` from `path_data.h` to `runPath()`.
- **`imagePath()`**: Sends `IMAGE_PATH` from `image_path_data.h` to `runPath()`.

### Setup and menu functions

- **`calibrateDrivetrain()`**: Calibrates the inertial sensor before the robot starts moving.
- **`printModeMenu()`**: Displays the preset-shape and dynamic-path choices on the Brain screen.
- **`displayShapes()`**: Lets the user choose a square, circle, or triangle using the Brain buttons.

### Preset-shape functions

- **`drawSquare(speed)`**: Drives four straight sides and makes three 90-degree turns to draw a square.
- **`drawCircle(speed)`**: Runs the two drive motors at different speeds until the inertial sensor measures one complete rotation.
- **`drawTriangle(speed)`**: Drives three straight sides and makes two 120-degree turns to draw a triangle.
- **`path_pre_shape()`**: Lowers the marker, calls the selected preset-shape function, and lifts the marker when drawing is complete.

### Main program

- **`main()`**: Calibrates the robot, displays the menus, reads the user's selection, and starts either the selected preset shape or the dynamic path.
