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

    subgraph Software_Logic [main.cpp]
        MAIN[main function] --> CALIB[calibrateDrivetrain]
        MAIN --> MENU[printModeMenu]
        
        MENU -->|Selection: Preset| SHAPE_SEL[displayShapes]
        MENU -->|Selection: Dynamic| DYN_PATH[dynamicPath / imagePath]

        SHAPE_SEL --> PRESET_EXEC[path_pre_shape]
        PRESET_EXEC --> SQ[drawSquare]
        PRESET_EXEC --> CI[drawCircle]
        PRESET_EXEC --> TR[drawTriangle]

        DYN_PATH --> PATH_PROC[Coordinate Processing]
        PATH_PROC -->|Calculate Angle| ROT_ROB[rotateRobot]
        PATH_PROC -->|Calculate Dist| DRIVE_SEG[drivePathSegment]
        
        %% Movement Primitives
        SQ & CI & TR & ROT_ROB & DRIVE_SEG --> MOTOR_CTRL[DriveMotors / motor_group]
        
        %% Feedback Loop
        ROT_ROB -->|Read| SENS_I
        DRIVE_SEG -->|Read| L_MOT
        DYN_PATH -->|Render| SCREEN
    end

    %% Data Flow
    PATH_H -->|Provides Coordinates| DYN_PATH
    MOTOR_CTRL --> L_MOT
    MOTOR_CTRL --> R_MOT
    SENS_I -->|Heading Feedback| ROT_ROB
    
    style External_Tools fill:#f9f,stroke:#333,stroke-width:2px
    style Hardware_Layer fill:#ccf,stroke:#333,stroke-width:2px
    style Software_Logic fill:#cfc,stroke:#333,stroke-width:2px
```
