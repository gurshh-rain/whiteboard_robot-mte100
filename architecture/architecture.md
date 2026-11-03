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
        L_MOT[Left Motor - Port 1]
        R_MOT[Right Motor - Port 6]
        SENS_I[Inertial Sensor]
        SENS_O[Optical Sensor - Port 3]
        SENS_D[Distance Sensor - Port 7]
        SENS_B[Bumper - Port 8]
        SENS_T[TouchLED - Port 2]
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
