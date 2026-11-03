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
