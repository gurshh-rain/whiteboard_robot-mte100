# Whiteboard Robot Architecture

This document describes the current H-drive implementation in `src/main.cpp`, including its hardware interfaces, coordinate systems, control flow, and every function defined in the file.

## System overview

```mermaid
flowchart TD
    PATH[path_data.h / image_path_data.h] --> RUN[runPath]
    MAIN[main] --> CAL[calibrateDrivetrain]
    MAIN --> MENU[printModeMenu]
    MENU --> PRESET[displayShapes]
    MENU --> IMAGE[imagePath]

    PRESET --> EXEC[path_pre_shape]
    EXEC --> SHAPES[drawSquare / drawCircle / drawTriangle]
    SHAPES --> VECTOR[driveHVector]

    IMAGE --> RUN
    RUN --> PREVIEW[Brain screen preview]
    RUN -->|USE_PURE_PURSUIT = true| PURE[purePursuitPath]
    RUN -->|USE_PURE_PURSUIT = false| POINT[pointToPointPath]
    PURE --> FOLLOW[followSubpath]
    POINT --> FOLLOW
    FOLLOW --> ODOM[updateOdometry]
    FOLLOW --> LOOK[findLookahead]
    FOLLOW --> MOTOR[spinHDriveMotor]

    MOTOR --> LEFT[Left motor: port 6]
    MOTOR --> RIGHT[Right motor: port 3]
    MOTOR --> HORIZONTAL[Horizontal motor: port 9]
    ODOM --> INERTIAL[Brain inertial sensor]
    EXEC --> MARKER[Marker motor: port 7]
```

The program has two user-facing modes:

1. **Preset shapes** use fixed H-drive vectors to draw a square, circle, or triangle.
2. **Dynamic mode** loads `IMAGE_PATH`, converts it to physical coordinates, previews it on the Brain screen, and follows it with the H-drive controller.

`dynamicPath()` provides the same pipeline for `ROBOT_PATH`, although the current menu calls `imagePath()`.

## Hardware layer

| Object | Port | Purpose |
|---|---:|---|
| `LeftDrive` | 6 | Forward/backward movement and heading correction |
| `RightDrive` | 3 | Forward/backward movement and heading correction; reversed in software |
| `HorizontalDrive` | 9 | Sideways movement |
| `MarkerMotor` | 7 | Raises and lowers the marker |
| `Optical9` | 5 | Configured but not currently read |
| `Distance12` | 12 | Used only by optional board calibration |
| `BrainInertial` | Internal | Heading measurement and heading-hold feedback |
| `Brain.Screen` | Internal | Menus, target preview, and estimated travelled path |

`DriveMotors` contains only `LeftDrive` and `RightDrive`. Code that must reset or stop the complete H-drive handles `HorizontalDrive` separately.

## Data model and coordinate systems

### Path points

Both path headers define points with four fields:

- `stroke`: identifies a continuous line that should be drawn without lifting the marker.
- `point`: stores the point's order within a stroke.
- `x`, `y`: source-image coordinates in pixels.

The path functions are templates because `PathPoint` and `ImagePathPoint` are different C++ types with the same fields.

### World/path frame

- Positive x is right in the source image.
- Positive y is down in the source image.
- `PIXELS_TO_UNITS` converts source pixels to centimetres.
- `PATH_SCALE` can shrink the converted path.
- Heading is measured in degrees from positive x using the inertial sensor's rotation convention.

### Robot frame

- Positive forward is produced by running the left and right motors forward together.
- Positive lateral is produced by running the horizontal motor forward.
- The path follower converts a world-frame target vector into robot-frame forward and lateral components.
- The robot holds its starting heading instead of rotating to face each path segment.

### Odometry state

`robotPose` stores estimated world x, y, and heading. `lastLeftDegrees`, `lastRightDegrees`, and `lastHorizontalDegrees` store previous encoder readings so each update integrates only new movement. `odometryHeadingOffset` maps the zeroed inertial reading to a world heading.

## Control flow

```mermaid
sequenceDiagram
    participant User
    participant Main
    participant Screen
    participant Controller
    participant Motors

    Main->>Controller: calibrateDrivetrain()
    Main->>Screen: printModeMenu()
    User->>Main: Select and confirm mode

    alt Preset mode
        Main->>Screen: displayShapes()
        User->>Main: Select shape
        Main->>Controller: path_pre_shape()
        Controller->>Motors: Lower marker
        Controller->>Motors: Repeated driveHVector()
        Controller->>Motors: Lift marker
    else Dynamic mode
        Main->>Controller: imagePath()
        Controller->>Screen: Draw target in grey
        Controller->>Motors: Transit with marker raised
        Controller->>Motors: Follow strokes with marker lowered
        Controller->>Screen: Draw estimated motion in white
    end
```

Board-dimension calibration is currently skipped. Therefore, `WHITEBOARD_WIDTH` and `WHITEBOARD_HEIGHT` normally remain zero and `PATH_SCALE` remains 1.

## Important tuning values

### Motion and conversion

- `PIXELS_TO_UNITS`: centimetres represented by one path pixel.
- `PATH_SPEED`: maximum path-following motor percentage.
- `MIN_PATH_SPEED`: minimum path speed near an endpoint.
- `SLOW_DOWN_GAIN`: converts remaining endpoint distance into additional speed.
- `DEGREES_PER_CM`: encoder conversion for the left/right wheels.
- `HORIZONTAL_DEGREES_PER_CM`: independent encoder conversion for the sideways wheel.
- `HEADING_HOLD_GAIN`: proportional correction from heading error to differential motor speed.

### Path processing

- `LOOKAHEAD_CM`: pure-pursuit lookahead radius. A larger value is smoother but cuts corners more.
- `MIN_POINT_SPACING_CM`: removes nearly duplicate source points.
- `CORNER_ANGLE_DEG`: splits a stroke at sharp corners.
- `END_TOLERANCE_CM`: endpoint distance accepted as complete.
- `MAX_STROKE_POINTS`: fixed capacity of the temporary stroke arrays.
- `USE_PURE_PURSUIT`: chooses continuous multi-point following when true and point-to-point following when false.

### Marker movement

- `MARKER_DOWN_SPEED`, `MARKER_UP_SPEED`: marker motor percentages.
- `MARKER_LIFT_DEGREES`: retraction from the detected contact position.
- `MARKER_STALL_DEGREES`: movement over 100 ms small enough to count as a stall.
- `MARKER_TIMEOUT_MSEC`: maximum lowering or lifting time.

## Function reference

### Marker control

#### `lowerMarker()`

Lowers the marker without relying on a pre-calibrated absolute position. It returns immediately when `markerIsDown` is already true, otherwise starts the motor at `MARKER_DOWN_SPEED` and waits 150 ms for the mechanism to begin moving.

The function then samples encoder position every 100 ms. Movement smaller than `MARKER_STALL_DEGREES` is interpreted as the marker touching the board. Contact position is saved in `markerContactPosition`; the motor brakes and `markerIsDown` becomes true. `MARKER_TIMEOUT_MSEC` prevents an endless wait, although a timeout is still treated as if the marker reached the board.

#### `liftMarker()`

Returns immediately if the marker is already raised. Otherwise, it reverses the marker motor until the encoder reaches `markerContactPosition - MARKER_LIFT_DEGREES` or the timeout expires. It then brakes and clears `markerIsDown`. Its reference position is meaningful only after a successful call to `lowerMarker()`.

### Legacy differential-drive helpers

These functions remain available for optional dimension calibration or experiments, but the active H-drive path and preset controllers do not use them.

#### `rotateRobot(float angle, int speed)`

Rotates relative to the current inertial reading. For magnitudes over 10 degrees, opposite left/right motor directions produce a coarse turn at the requested speed until the robot is within about 10 degrees. After braking and settling for 200 ms, an 8% fine correction runs until heading is within 2 degrees.

Angles from 2 to 10 degrees skip the coarse phase, and angles within ±2 degrees do nothing. This blocking function has no timeout, so a stalled motor or failed inertial sensor can prevent it from returning.

#### `drivePathSegment(float targetDegrees)`

Resets the left/right encoders and drives both motors forward. It begins at `PATH_SPEED`, drops to 10% during the final 30 motor degrees, and uses the left encoder as its completion measurement. For a target shorter than 30 degrees, slowdown begins halfway through.

This older helper does not use the horizontal wheel, does not correct heading, and does not stop the group before returning.

### Screen mapping

#### `screenX(float xCm, ScreenMap map)`

Converts a world x coordinate in centimetres to a Brain-screen x coordinate. It subtracts `map.minX`, multiplies by `map.scale`, and adds a five-pixel display margin.

#### `screenY(float yCm, ScreenMap map)`

Performs the same conversion for world y. No inversion is needed because source-image y and screen y both increase downward.

### Odometry and angle utilities

#### `resetOdometry(float x, float y, float heading = 0)`

Establishes a new world pose. It zeroes inertial rotation, stores the requested world heading in `odometryHeadingOffset`, writes `robotPose`, and snapshots all three drive encoders. The snapshots ensure motion that happened before the reset is not counted by the next update.

#### `updateOdometry()`

Reads all three encoders. Average left/right change becomes forward distance, while horizontal encoder change becomes lateral distance. Both are converted from degrees to centimetres.

The function reads inertial heading and rotates robot-frame translation into the world frame:

```text
world_dx = forward * cos(heading) - lateral * sin(heading)
world_dy = forward * sin(heading) + lateral * cos(heading)
```

It uses the average of old and new headings during this transformation, then accumulates x/y and saves the new heading and encoder values. The model assumes the horizontal wheel is near the rotation centre; it does not subtract sideways encoder movement caused purely by rotation.

#### `wrapAngle(float angle)`

Normalizes an angle to the range -180 through 180 degrees by adding or subtracting 360. This lets heading control use the shortest signed angular correction.

#### `spinHDriveMotor(motor &driveMotor, float speed)`

Converts a signed speed into VEX's direction-plus-positive-magnitude API. Non-negative values spin forward, while negative values spin in reverse using their absolute magnitude.

#### `headingErrorTo(float x, float y)`

Uses `atan2` to calculate the heading from `robotPose` to a target, subtracts the current heading, and normalizes the result. It belongs to the older turn-to-face approach and is not currently called by the fixed-heading H-drive follower.

### Lookahead path following

#### `findLookahead(const float *xs, const float *ys, int count, float &progress, float &lookX, float &lookY)`

Finds an intersection between the path polyline and a `LOOKAHEAD_CM` circle centred on the robot. For each path segment, it substitutes the segment equation into the circle equation, producing a quadratic. A negative discriminant means that segment does not cross the circle.

Valid roots give a segment fraction `t` from 0 to 1. `progress` is a fractional segment index, so 2.5 means halfway between points 2 and 3. The function accepts only an intersection at or beyond existing progress and tries the farther root first. On success it updates `progress`, `lookX`, and `lookY` by reference. If no intersection is found, it returns false and leaves the previous lookahead point available.

#### `followSubpath(const float *xs, const float *ys, int count, ScreenMap map, bool drawing = true)`

Follows one continuous polyline with simultaneous forward and sideways movement. It rejects fewer than two points, stores endpoint information, and then runs a 20 ms control loop.

Each loop:

1. Updates odometry and, when `drawing` is true, draws estimated movement in white.
2. Stops within `END_TOLERANCE_CM` or after passing the endpoint along the final segment.
3. Uses the endpoint directly when close; otherwise updates the lookahead intersection.
4. Rotates target displacement into robot-frame forward/lateral ratios.
5. Selects speed from endpoint distance, capped by `PATH_SPEED`.
6. Adds proportional heading correction to the left motor and subtracts it from the right.
7. Scales all three outputs together if any exceeds 100%, preserving the vector direction.

It brakes all three drive motors and performs one final odometry update. The loop has no timeout, so loss of encoder progress can make it block indefinitely.

#### `cornerAngle(const float *xs, const float *ys, int i)`

Calculates incoming and outgoing segment headings at point `i`, normalizes their difference, and returns its absolute value. A value above `CORNER_ANGLE_DEG` causes `purePursuitPath()` to end one subpath and begin another. With the H-drive this creates a stop/restart at the corner, not a physical pivot.

#### `purePursuitPath(const Point *path, int count, ScreenMap map)`

Processes an entire multi-stroke path. It converts the first source point to a world origin, resets odometry, and collects one stroke at a time into fixed `xs` and `ys` arrays.

Source points are converted to scaled centimetres. Near-duplicates are discarded according to `MIN_POINT_SPACING_CM`, and storage is capped by `MAX_STROKE_POINTS`. Before a new stroke, a two-point transit is followed with the marker raised and screen tracing disabled. The marker is then lowered and the stroke is split at sharp corners for separate `followSubpath()` calls.

The marker is raised after every stroke and the complete drivetrain is stopped at the end. The function assumes every stroke produces at least one usable point.

### Alternative path execution

#### `pointToPointPath(const Point *path, int count, ScreenMap map)`

Processes every adjacent pair as an independent two-point H-drive subpath. Equal stroke IDs lower the marker; a changed stroke ID raises it. Duplicate pairs shorter than one source pixel are ignored.

Unlike the old differential-drive implementation, this function does not turn toward each point. It uses the same H-drive follower but stops at every source point instead of following a smooth multi-point section.

#### `runPath(const Point *path, int count)`

Prepares and dispatches a complete path. It scans the source bounding box, converts dimensions to centimetres, and clamps dimensions to at least 1 cm to avoid screen-scale division by zero.

`PATH_SCALE` starts at 1. If board dimensions are available, the smaller width/height ratio is used to preserve aspect ratio, and the path is never enlarged. A `ScreenMap` fits the result inside approximately 150 by 98 screen pixels.

The target is drawn in grey only between points sharing a stroke ID. `USE_PURE_PURSUIT` then selects `purePursuitPath()` or `pointToPointPath()`. The input must be non-empty because the function accesses `path[0]`.

#### `dynamicPath()`

Calls `runPath(ROBOT_PATH, PATH_POINTS_COUNT)`. It is a thin adapter for `path_data.h` and is not currently selected by `main()`.

#### `imagePath()`

Calls `runPath(IMAGE_PATH, IMAGE_PATH_POINTS_COUNT)`. This adapter is used by the current dynamic menu option.

### Startup and menus

#### `calibrateDrivetrain()`

Prints calibration status, starts the internal inertial sensor calibration, and polls every 25 ms until it finishes. It then clears the display and returns the cursor to row 1, column 1.

#### `printModeMenu()`

Redraws the top-level menu from global state. `selectedMode == 0` highlights preset shapes; the other state highlights dynamic mode. It displays `CONFIRMED` or `PRESS CHECK` according to `selectionConfirmed`. It does not read buttons itself.

#### `displayShapes()`

Runs the shape menu until `shape_selected` becomes true. Left and right modify `pre_shape_selection` with wraparound across square, circle, and triangle. Check confirms the choice. Every input waits for button release so one press is not counted repeatedly.

The global selection flags are not reset inside this function, so calling it again during the same run would reuse the prior confirmation unless the caller resets them.

### Preset H-drive movement

#### `presetScale()`

Returns 1 while board dimensions are unknown. With measured dimensions, it divides the smaller board side by the nominal 30 cm shape size and caps the result at 1. Presets can therefore shrink but never enlarge.

#### `driveHVector(float forwardCm, float lateralCm, int speed)`

Drives one robot-frame displacement while holding inertial heading. It computes vector length, ignores a negligible vector, normalizes forward/lateral ratios, and resets all drive encoders.

During movement it slows toward 10% over the final 3 cm, applies inertial correction differentially to the left/right motors, and sends the lateral component to the horizontal motor. Measured forward and lateral travel are projected onto the requested vector to calculate progress. All motors brake once projected progress reaches the vector length.

The function has no timeout. It can wait forever if an encoder fails or a wheel cannot produce progress.

#### `drawSquare(int speed)`

Uses a scaled 30 cm side and commands forward, right, backward, and left vectors. The robot keeps the same body heading at all four corners and pauses 250 ms after each side.

#### `drawCircle(int speed)`

Approximates a scaled 15 cm-radius circle with 48 chords. Each next Cartesian point is computed with sine and cosine, and the difference from the previous point is sent to `driveHVector()`. Every chord is a separate stop/start movement.

#### `drawTriangle(int speed)`

Commands three equal scaled vectors at 0, 120, and 240 degrees. Their vector sum returns to the starting point, producing an equilateral triangle while body heading remains fixed.

#### `path_pre_shape()`

Zeroes inertial rotation, lowers the marker, dispatches the selected shape at 50% speed, and raises the marker afterward. Selection 0 is square, 1 is circle, and other values select triangle.

### Optional board calibration

#### `calibrateDimensions()`

Implements the older turn-and-drive calibration strategy. For each of four edges, it resets the left/right encoders, drives at 40%, waits on the distance-sensor condition, converts average encoder rotation into centimetres, and stores the first two legs as board width and height. It calls `rotateRobot(90, 20)` between legs.

This function is disabled in `main()`, does not use the horizontal wheel, and must have its sensor condition and physical setup verified before being enabled.

### Program entry point

#### `main()`

Calibrates the inertial sensor, displays the mode menu, and polls left, right, and check buttons every 20 ms. Left selects presets, right selects dynamic mode, and check confirms. Each button handler waits for release.

Preset mode clears the screen, calls `displayShapes()`, and runs `path_pre_shape()`. Dynamic mode clears the screen and calls `imagePath()`. Board calibration is intentionally skipped. The program ends after the selected drawing routine returns.

## Current limitations

- The horizontal motor's configured direction must match its physical installation.
- `DEGREES_PER_CM` and `HORIZONTAL_DEGREES_PER_CM` require independent physical measurements.
- Wheel slip directly affects encoder odometry, especially during sideways motion.
- Path-following and preset-vector loops do not have motion timeouts.
- Path code assumes non-empty arrays and at least one usable point per stroke.
- Marker stall detection cannot distinguish board contact from another mechanical jam.
- `calibrateDimensions()`, `rotateRobot()`, `drivePathSegment()`, and `headingErrorTo()` are legacy relative to the active H-drive controller.
- The optical sensor is configured but unused.

<details>
<summary>Archived differential-drive documentation</summary>

The content below documents the older differential-drive implementation and is retained only as historical project context.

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

</details>
