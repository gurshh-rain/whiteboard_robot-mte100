# Whiteboard robot architecture

The VEX IQ2 robot draws by translating along two fixed board axes. It does not measure heading or command turns. Before starting, raise the marker, place it over the drawing's first point, and align forward travel with increasing image x and sideways travel with increasing image y. All positions in the motion controller are in centimetres.

## One drawing per run

```mermaid
flowchart TD
    A[main: construct WhiteboardRobot] --> B[run: select mode on the Brain]
    B --> C[Preset: square, circle or triangle]
    B --> D[Dynamic: drawn or image path]
    C --> E[driveHVector: move by relative displacement]
    D --> F[runPath: scale and preview points]
    F --> G[purePursuitPath or pointToPointPath]
    G --> H[followSubpath: move toward a target]
    E --> H
    H --> I[driveAxes: encoder PID and wheel synchronization]
    E --> J[shutdownRobot]
    G --> J
```

Left and Right navigate the menus; Check confirms. The selection logic waits for button release before proceeding. There is no inertial calibration step.

## Data ownership

| Data | Scope and lifetime |
|---|---|
| Hardware handles, tuning values, menu choices, marker state, cancellation flags, encoder history and `Pose {x, y}` | Private members of the single `WhiteboardRobot` created locally in `main`. `run()` is its public entry point. |
| Drawn and image coordinates | The two desktop exporters generate `drawnPathData()` and `imagePathData()`. Each function owns a local `static const PathPoint[]`: the data stays valid after return without being copied onto the Brain's stack. |
| Path passed to the controller | A `PathView` pairs a read-only pointer with a count derived from the array size. Both sources use `PathPoint {stroke, point, x, y}`; array order is traversal order and a change of `stroke` marks pen-up travel. No templates or global path variables are needed. |
| Stroke workspace | `purePursuitPath` reuses two function-local static buffers of 600 floats each. Only the active prefix is read; `n` starts at zero for each stroke. Keeping them off the stack matters on the Brain. |
| Screen mapping, path progress, stall timers | Local to the operation using them. `ScreenMap` maps board coordinates to screen pixels; it does not change motor travel. |

## Motion and feedback

- **Drive axes:** Independent forward and sideways position PID loops use encoder position error in cm, a bounded near-target integral, and filtered encoder velocity for damping. A left/right encoder trim slows the leading forward wheel. Commands are scaled together to respect the speed limit.
- **Preset shapes:** `driveHVector` adds each relative vector to the planned endpoint, not the measured stopping point. The shared controller tracks a target just ahead on the segment and brakes within 0.1 cm of the endpoint in encoder coordinates. The circle uses 48 short vectors.
- **Drawing size:** After any board-fit reduction, hand-drawn paths use `DRAWN_PATH_SCALE` (0.5) and presets use `PRESET_SCALE` (0.4). With no board limits, a preset square has 12 cm sides. Image paths use the board-fit size without this extra reduction.
- **Dynamic paths:** `runPath` converts pixels at 0.1 cm/pixel, fits the path when both board dimensions are set, and applies the selected size factor. The grey preview shows the target; the white trace shows encoder-estimated movement with the marker down. Drawn mode follows consecutive point pairs with a screen-scale-aware endpoint tolerance. Image mode defaults to `purePursuitPath`, which filters close points and splits strokes at sharp corners. Disable `USE_PURE_PURSUIT` to visit consecutive image points instead.
- **Odometry:** `resetOdometry` records starting encoder readings. `updateOdometry` adds the average left/right encoder increment to x and the horizontal increment to y after converting each axis from degrees to centimetres. Wheel slip or chassis twist is not corrected.

## Marker, shutdown and limits

`lowerMarker` drives port 5 down until encoder movement falls below 2 degrees per 100 ms or its timeout expires. `liftMarker` retracts toward a position 90 degrees above the recorded stopping point, also with a timeout. A timeout limits motor run time; it is not confirmation of contact or clearance.

During drive loops, Check requests cancellation. About one second without movement of at least the endpoint tolerance triggers a stall stop. On shutdown the program brakes the forward and horizontal axes, attempts to lift the marker and reports completion, cancellation or a drive stall. The optical (8) and distance (12) sensors are configured but do not detect board edges. Size and place the drawing to fit the usable area; in lookahead mode, points beyond 600 retained points in one stroke are skipped.
