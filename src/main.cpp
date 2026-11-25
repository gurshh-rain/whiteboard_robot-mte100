// IQ2 whiteboard H-drive: +x is forward, +y is the sideways wheel.
#include <math.h>
#include "path_data.h"
#include "image_path_data.h"
#include "vex.h"

using namespace vex;

class WhiteboardRobot {
brain Brain;

motor LeftDrive = motor(PORT7, 1, false);
motor RightDrive = motor(PORT6, 1, true);
motor HorizontalDrive = motor(PORT4, 1, false);

motor_group DriveMotors = motor_group(LeftDrive, RightDrive);

motor MarkerMotor = motor(PORT5, 1, false);
distance Distance12 = distance(PORT8);
optical Optical9 = optical(PORT12);
touchled StartTouch = touchled(PORT11);
inertial BrainInertial = inertial();  // built-in gyro, + = turned clockwise

//marker state; run() owns one and passes it to whatever moves the marker
struct MarkerState {
  bool isDown = false;
  float contactPosition = 0;
};

//why a drawing stopped; run() owns one and passes it to whatever drives
struct DriveStatus {
  bool drawingCancelled = false;
  bool driveStalled = false;
};

//drives the marker down gently until it touches the board, then locks it there
void lowerMarker(MarkerState &marker) {
  const int MARKER_DOWN_SPEED = 10;
  const float MARKER_STALL_DEGREES = 2;   //contact = travel drops below this per 100ms (free travel ~5 deg/100ms at 8%)
  const int MARKER_TIMEOUT_MSEC = 2000;
  const float MARKER_PRESS_TORQUE = 15;   //percent; caps how hard the marker can push while finding the board
  if (marker.isDown) {
    return;
  }

  MarkerMotor.setMaxTorque(MARKER_PRESS_TORQUE, percent);
  MarkerMotor.spin(forward, MARKER_DOWN_SPEED, percent);
  //let it get moving before checking for a stall
  wait(150, msec);

  float lastPosition = MarkerMotor.position(degrees);
  int elapsed = 150;
  bool markerMoving = true;
  while (elapsed < MARKER_TIMEOUT_MSEC && markerMoving) {
    wait(100, msec);
    elapsed += 100;
    float position = MarkerMotor.position(degrees);
    if (fabs(position - lastPosition) < MARKER_STALL_DEGREES) {
      markerMoving = false;
    } else {
      lastPosition = position;
    }
  }

  marker.contactPosition = MarkerMotor.position(degrees);
  //lock the marker at the contact point so it doesn't creep down (or get pushed up) while driving
  MarkerMotor.setMaxTorque(100, percent);
  MarkerMotor.stop(hold);
  marker.isDown = true;
}

void liftMarker(MarkerState &marker) {
  const int MARKER_UP_SPEED = 30;
  const float MARKER_LIFT_DEGREES = 90;   //how far above the contact point to lift
  const int MARKER_TIMEOUT_MSEC = 2000;
  if (!marker.isDown) {
    return;
  }

  MarkerMotor.setMaxTorque(100, percent);
  MarkerMotor.spin(reverse, MARKER_UP_SPEED, percent);

  int elapsed = 0;
  while (MarkerMotor.position(degrees) > marker.contactPosition - MARKER_LIFT_DEGREES &&
         elapsed < MARKER_TIMEOUT_MSEC) {
    wait(20, msec);
    elapsed += 20;
  }

  MarkerMotor.stop(brake);
  marker.isDown = false;
}


// Set false to visit each input point instead of following smooth subpaths.
const bool USE_PURE_PURSUIT = true;

const float DEG_TO_RAD = 3.14159 / 180.0;


// Both encoders and path coordinates use the same fixed board axes.
struct Pose {
  float x;
  float y;
};

Pose robotPose = {0, 0};
float lastLeftDegrees = 0;
float lastRightDegrees = 0;
float lastHorizontalDegrees = 0;

//maps path cm back onto the brain screen
struct ScreenMap {
  float minX;
  float minY;
  float scale;
};

int screenX(float xCm, ScreenMap map) {
  return 5 + (xCm - map.minX) * map.scale;
}

int screenY(float yCm, ScreenMap map) {
  return 5 + (yCm - map.minY) * map.scale;
}

void resetOdometry(float x, float y) {
  robotPose = {x, y};
  lastLeftDegrees = LeftDrive.position(degrees);
  lastRightDegrees = RightDrive.position(degrees);
  lastHorizontalDegrees = HorizontalDrive.position(degrees);
}

void updateOdometry() {
  const float DEGREES_PER_CM = 18.0;             //motor degrees per cm of travel (200mm wheel)
  const float HORIZONTAL_DEGREES_PER_CM = 18.0;
  float left = LeftDrive.position(degrees);
  float right = RightDrive.position(degrees);
  float horizontal = HorizontalDrive.position(degrees);
  float forwardCm = ((left - lastLeftDegrees) + (right - lastRightDegrees)) / 2.0 / DEGREES_PER_CM;
  float lateralCm = (horizontal - lastHorizontalDegrees) / HORIZONTAL_DEGREES_PER_CM;
  lastLeftDegrees = left;
  lastRightDegrees = right;
  lastHorizontalDegrees = horizontal;

  robotPose.x += forwardCm;
  robotPose.y += lateralCm;
}

float wrapAngle(float angle) {
  while (angle > 180) {
    angle -= 360;
  }
  while (angle < -180) {
    angle += 360;
  }
  return angle;
}

void spinHDriveMotor(motor &driveMotor, float speed) {
  if (speed >= 0) {
    driveMotor.spin(forward, speed, percent);
  } else {
    driveMotor.spin(reverse, -speed, percent);
  }
}

struct AxisPid {
  float integral = 0;
  float velocity = 0;
};

float axisCommand(AxisPid &pid, float error, float displacement, int controlMs) {
  const float POSITION_KP = 32.0f;  // percent / cm
  const float POSITION_KI = 8.0f;   // percent / (cm * s)
  const float POSITION_KD = 0.45f;  // percent / (cm / s)
  const float dt = controlMs / 1000.0f;
  // Integrate only near the target; differentiate encoder motion, not target jumps.
  if (fabs(error) > 1.0f || error * pid.integral < 0) pid.integral = 0;
  if (fabs(error) <= 1.0f)
    pid.integral = fmax(-0.5f, fmin(0.5f, pid.integral + error * dt));
  pid.velocity += 0.25f * (displacement / dt - pid.velocity);
  return POSITION_KP * error + POSITION_KI * pid.integral - POSITION_KD * pid.velocity;
}

void driveAxes(float forwardSpeed, float lateralSpeed, float speedLimit) {
  const float MIN_DRIVE_SPEED = 8;        //percent; lowest command that still moves the robot
  const float HEADING_GAIN = 2.0f;        // percent of steering per degree off the start heading
  const float MAX_HEADING_TRIM = 15.0f;   // percent
  // Tiny commands near a target can't overcome friction; push at least MIN_DRIVE_SPEED.
  float push = fmax(fabs(forwardSpeed), fabs(lateralSpeed));
  if (push > 0 && push < MIN_DRIVE_SPEED) {
    forwardSpeed *= MIN_DRIVE_SPEED / push;
    lateralSpeed *= MIN_DRIVE_SPEED / push;
  }
  // Steer back to the heading saved at the start (turned right -> left wheel slows).
  float headingError = BrainInertial.rotation(degrees);
  float trim = fmax(-MAX_HEADING_TRIM, fmin(MAX_HEADING_TRIM, HEADING_GAIN * headingError));
  float left = forwardSpeed - trim, right = forwardSpeed + trim;
  float peak = fmax(fabs(lateralSpeed), fmax(fabs(left), fabs(right)));
  float scale = speedLimit / fmax(peak, speedLimit);
  spinHDriveMotor(LeftDrive, left * scale);
  spinHDriveMotor(RightDrive, right * scale);
  spinHDriveMotor(HorizontalDrive, lateralSpeed * scale);
}

//turn angle at point i between segment (i-1 -> i) and (i -> i+1)
float cornerAngle(const float *xs, const float *ys, int i) {
  float inHeading = atan2(ys[i] - ys[i - 1], xs[i] - xs[i - 1]) / DEG_TO_RAD;
  float outHeading = atan2(ys[i + 1] - ys[i], xs[i + 1] - xs[i]) / DEG_TO_RAD;
  return fabs(wrapAngle(outHeading - inHeading));
}

float distanceToSegment(const float *xs, const float *ys, int i) {
  float dx = xs[i + 1] - xs[i], dy = ys[i + 1] - ys[i];
  float t = ((robotPose.x - xs[i]) * dx + (robotPose.y - ys[i]) * dy) / fmax(dx * dx + dy * dy, 0.0001f);
  t = fmax(0.0f, fmin(1.0f, t));
  return hypot(xs[i] + t * dx - robotPose.x, ys[i] + t * dy - robotPose.y);
}

//speed cap that ramps down approaching each upcoming turn; sharper turns brake harder.
//the end of the subpath is a full stop, so it brakes fully.
float cornerSpeedLimit(const float *xs, const float *ys, int count, int robotSegment, float speedLimit) {
  const float CORNER_ANGLE_DEG = 50.0;    //full-braking corner angle; keep equal to the one in purePursuitPath
  const float CORNER_SLOWDOWN_CM = 3.0;   //start braking this far (along the path) before a turn
  const float CORNER_MIN_SPEED = 12;      //percent at the apex of a full stop-turn
  float minSpeed = fmin(speedLimit, CORNER_MIN_SPEED);
  float limit = speedLimit;
  float along = hypot(xs[robotSegment + 1] - robotPose.x, ys[robotSegment + 1] - robotPose.y);
  for (int k = robotSegment + 1; k < count && along < CORNER_SLOWDOWN_CM; k++) {
    float severity = k == count - 1 ? 1.0f : fmin(1.0f, cornerAngle(xs, ys, k) / CORNER_ANGLE_DEG);
    float closeness = 1.0f - along / CORNER_SLOWDOWN_CM;
    limit = fmin(limit, speedLimit - severity * closeness * (speedLimit - minSpeed));
    if (k < count - 1) along += hypot(xs[k + 1] - xs[k], ys[k + 1] - ys[k]);
  }
  return limit;
}

//finds where the lookahead circle crosses the path, never moving backwards.
//progress is a fractional segment index (2.5 = halfway along segment 2)
bool findLookahead(const float *xs, const float *ys, int count, float lookahead, float &progress,
                   float &lookX, float &lookY) {
  for (int i = (int)progress; i < count - 1; i++) {
    float dx = xs[i + 1] - xs[i];
    float dy = ys[i + 1] - ys[i];
    float fx = xs[i] - robotPose.x;
    float fy = ys[i] - robotPose.y;

    float a = dx * dx + dy * dy;
    float b = 2 * (fx * dx + fy * dy);
    float c = fx * fx + fy * fy - lookahead * lookahead;
    float discriminant = b * b - 4 * a * c;
    if (a < 0.0001 || discriminant < 0) {
      continue;
    }

    discriminant = sqrt(discriminant);
    //try the intersection further along the segment first
    float options[2] = {(-b + discriminant) / (2 * a), (-b - discriminant) / (2 * a)};
    for (int k = 0; k < 2; k++) {
      float t = options[k];
      if (t >= 0 && t <= 1 && i + t >= progress) {
        progress = i + t;
        lookX = xs[i] + t * dx;
        lookY = ys[i] + t * dy;
        return true;
      }
    }
  }
  return false;
}

//follows one smooth piece of path (no sharp corners) with pure pursuit
void followSubpath(const float *xs, const float *ys, int count, ScreenMap map,
                   bool drawing, int speedLimit, DriveStatus &status) {
  const float LOOKAHEAD_CM = 1.0;      //bigger = smoother but cuts corners more
  const float END_TOLERANCE_CM = 0.5;  //keep equal to the one in purePursuitPath
  const int CONTROL_MS = 10;
  if (count < 2) {
    return;
  }

  float endX = xs[count - 1];
  float endY = ys[count - 1];
  // For individual segments, aim within a preview pixel (subject to motor resolution).
  const float tolerance = fmin(0.1f, fmax(0.04f, 0.75f / map.scale));
  AxisPid forwardPid, lateralPid;

  float progress = 0;
  int robotSegment = 0;  //segment the robot itself is on (the lookahead runs ahead of it)
  float lookX = xs[1];
  float lookY = ys[1];

  Brain.Screen.setPenColor(color::white);

  bool pathFinished = false;
  float checkpointX = robotPose.x, checkpointY = robotPose.y;
  int stillMs = 0;
  while (!pathFinished && !status.drawingCancelled) {
    float prevX = robotPose.x;
    float prevY = robotPose.y;
    updateOdometry();
    if (hypot(robotPose.x - checkpointX, robotPose.y - checkpointY) >= tolerance) {
      checkpointX = robotPose.x;
      checkpointY = robotPose.y;
      stillMs = 0;
    }
    status.driveStalled = stillMs >= 1000;
    status.drawingCancelled = status.driveStalled || Brain.buttonCheck.pressing();
    if (drawing) {
      Brain.Screen.drawLine(screenX(prevX, map), screenY(prevY, map),
                            screenX(robotPose.x, map), screenY(robotPose.y, map));
    }

    float toEndX = endX - robotPose.x;
    float toEndY = endY - robotPose.y;
    float distanceToEnd = sqrt(toEndX * toEndX + toEndY * toEndY);

    if (progress >= count - 2 && distanceToEnd < tolerance) {
      pathFinished = true;
    }

    if (!pathFinished && !status.drawingCancelled) {
      if (count == 2) {
        // Aim just ahead on the line, so a lagging axis is corrected en route.
        float dx = endX - xs[0], dy = endY - ys[0];
        float length = hypot(dx, dy);
        float along = ((robotPose.x - xs[0]) * dx + (robotPose.y - ys[0]) * dy)
                      / fmax(length, 0.0001f);
        float fraction = fmin(1.0f, (fmax(0.0f, along) + 1.5f) / fmax(length, 0.0001f));
        lookX = xs[0] + fraction * dx;
        lookY = ys[0] + fraction * dy;
      } else if (progress >= count - 2 && distanceToEnd < LOOKAHEAD_CM) {
        lookX = endX;
        lookY = endY;
        progress = count - 1;
      } else if (!findLookahead(xs, ys, count, LOOKAHEAD_CM, progress, lookX, lookY)) {
        // A small loop can fit entirely inside the lookahead circle.
        // Visit its remaining points in order instead of jumping to its end.
        int next = (int)progress + 1;
        if (next >= count) next = count - 1;
        lookX = xs[next];
        lookY = ys[next];
        if (hypot(lookX - robotPose.x, lookY - robotPose.y) < END_TOLERANCE_CM) {
          progress = next;
        }
      }

      while (robotSegment < count - 2 &&
             distanceToSegment(xs, ys, robotSegment + 1) <= distanceToSegment(xs, ys, robotSegment)) {
        robotSegment++;
      }

      float forwardSpeed = axisCommand(forwardPid, lookX - robotPose.x, robotPose.x - prevX, CONTROL_MS);
      float lateralSpeed = axisCommand(lateralPid, lookY - robotPose.y, robotPose.y - prevY, CONTROL_MS);
      driveAxes(forwardSpeed, lateralSpeed,
                cornerSpeedLimit(xs, ys, count, robotSegment, speedLimit));
      wait(CONTROL_MS, msec);
      stillMs += CONTROL_MS;
    }
  }

  DriveMotors.stop(brake);
  HorizontalDrive.stop(brake);
  updateOdometry();
}

void purePursuitPath(const PathPoint *path, int count, ScreenMap map,
                     float pixelsToUnits, float pathScale, int drawSpeed, int pathSpeed,
                     MarkerState &marker, DriveStatus &status) {
  const int MAX_STROKE_POINTS = 600;
  static float xs[MAX_STROKE_POINTS];
  static float ys[MAX_STROKE_POINTS];
  const float MIN_POINT_SPACING_CM = 0.5;  //drop points closer than this
  const float CORNER_ANGLE_DEG = 50.0;     //sharper than this: start a new subpath
  const float END_TOLERANCE_CM = 0.5;      //keep equal to the one in followSubpath

  //robot starts on the first point facing +x
  float originX = path[0].x * pixelsToUnits;
  float originY = path[0].y * pixelsToUnits;
  resetOdometry(originX, originY);

  int i = 0;
  while (i < count && !status.drawingCancelled) {
    //collect one stroke in cm, dropping near-duplicate points
    int stroke = path[i].stroke;
    int n = 0;
    while (i < count && path[i].stroke == stroke && !status.drawingCancelled) {
      float x = originX + (path[i].x - path[0].x) * pixelsToUnits * pathScale;
      float y = originY + (path[i].y - path[0].y) * pixelsToUnits * pathScale;
      bool farEnough = n == 0 ||
          sqrt((x - xs[n - 1]) * (x - xs[n - 1]) + (y - ys[n - 1]) * (y - ys[n - 1])) >= MIN_POINT_SPACING_CM;
      if (farEnough && n < MAX_STROKE_POINTS) {
        xs[n] = x;
        ys[n] = y;
        n++;
      }
      i++;
    }

    //drive straight to the start of the stroke with the marker up
    if (!status.drawingCancelled) {
      float gapX = xs[0] - robotPose.x;
      float gapY = ys[0] - robotPose.y;
      if (sqrt(gapX * gapX + gapY * gapY) > END_TOLERANCE_CM) {
        liftMarker(marker);
        float transitX[2] = {robotPose.x, xs[0]};
        float transitY[2] = {robotPose.y, ys[0]};
        followSubpath(transitX, transitY, 2, map, false, pathSpeed, status);
      }
    }

    if (!status.drawingCancelled) {
      lowerMarker(marker);
    }

    //split the stroke at sharp corners so the robot stops before changing direction
    int start = 0;
    for (int j = 1; j < n && !status.drawingCancelled; j++) {
      if (j == n - 1 || cornerAngle(xs, ys, j) > CORNER_ANGLE_DEG) {
        followSubpath(xs + start, ys + start, j - start + 1, map, true, drawSpeed, status);
        start = j;
      }
    }
    liftMarker(marker);
  }
  DriveMotors.stop(brake);
  HorizontalDrive.stop(brake);
}

void pointToPointPath(const PathPoint *path, int count, ScreenMap map,
                      float pixelsToUnits, float pathScale, int drawSpeed, int pathSpeed,
                      MarkerState &marker, DriveStatus &status) {
  float originX = path[0].x * pixelsToUnits;
  float originY = path[0].y * pixelsToUnits;
  resetOdometry(originX, originY);
  for (int i = 1; i < count && !status.drawingCancelled; i++) {
    PathPoint prev = path[i - 1];
    PathPoint curr = path[i];

    float dx = curr.x - prev.x;
    float dy = curr.y - prev.y;
    float pixelDistance = sqrt(dx * dx + dy * dy);
    bool drawing = prev.stroke == curr.stroke;

    //marker up when moving between strokes
    if (drawing) {
      lowerMarker(marker);
    } else {
      liftMarker(marker);
    }

    //ignore duplicate points
    if (pixelDistance >= 1) {
      float segmentX[2] = {
          originX + (prev.x - path[0].x) * pixelsToUnits * pathScale,
          originX + (curr.x - path[0].x) * pixelsToUnits * pathScale};
      float segmentY[2] = {
          originY + (prev.y - path[0].y) * pixelsToUnits * pathScale,
          originY + (curr.y - path[0].y) * pixelsToUnits * pathScale};
      followSubpath(segmentX, segmentY, 2, map, drawing, drawing ? drawSpeed : pathSpeed, status);
    }
  }
  DriveMotors.stop(brake);
  HorizontalDrive.stop(brake);
  liftMarker(marker);
}

void runPath(const PathPoint *path, int count, float sizeFactor, bool useLookahead,
             MarkerState &marker, DriveStatus &status) {
  const float PIXELS_TO_UNITS = 0.1;
  const int PATH_SPEED = 50;  // marker up, moving between strokes
  const int DRAW_SPEED = 25;  // marker down: slower for cleaner lines
  const float WHITEBOARD_WIDTH = 0;   // cm; 0 = not measured, so the path isn't fitted to the board
  const float WHITEBOARD_HEIGHT = 0;  // keep equal to the ones in presetScale
  status.drawingCancelled = false;
  if (count < 2) {
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("INVALID PATH");
    return;
  }

  int minX = path[0].x, maxX = path[0].x;
  int minY = path[0].y, maxY = path[0].y;
  for (int i = 1; i < count; i++) {
    if (path[i].x < minX) minX = path[i].x;
    if (path[i].x > maxX) maxX = path[i].x;
    if (path[i].y < minY) minY = path[i].y;
    if (path[i].y > maxY) maxY = path[i].y;
  }
  float pathWidth = (maxX - minX) * PIXELS_TO_UNITS;
  float pathHeight = (maxY - minY) * PIXELS_TO_UNITS;
  if (pathWidth < 1) pathWidth = 1;
  if (pathHeight < 1) pathHeight = 1;

  float pathScale = 1;
  if (WHITEBOARD_WIDTH > 0 && WHITEBOARD_HEIGHT > 0) {
    float scaleX = WHITEBOARD_WIDTH / pathWidth;
    float scaleY = WHITEBOARD_HEIGHT / pathHeight;
    pathScale = scaleX < scaleY ? scaleX : scaleY;
    if (pathScale > 1) pathScale = 1;
  }
  pathScale *= sizeFactor;

  //map the scaled path (in cm) onto the brain screen
  float originX = path[0].x * PIXELS_TO_UNITS;
  float originY = path[0].y * PIXELS_TO_UNITS;
  float mapMinX = originX + (minX - path[0].x) * PIXELS_TO_UNITS * pathScale;
  float mapMinY = originY + (minY - path[0].y) * PIXELS_TO_UNITS * pathScale;
  float screenScaleX = 150.0 / (pathWidth * pathScale);
  float screenScaleY = 98.0 / (pathHeight * pathScale);
  float screenScale = screenScaleX < screenScaleY ? screenScaleX : screenScaleY;
  ScreenMap map = {mapMinX, mapMinY, screenScale};

  Brain.Screen.clearScreen(color::black);
  Brain.Screen.setPenWidth(2);
  Brain.Screen.setPenColor("#404040");

  //draw grey path
  for (int i = 1; i < count; i++) {
    if (path[i - 1].stroke == path[i].stroke) {
      Brain.Screen.drawLine(
          screenX(originX + (path[i - 1].x - path[0].x) * PIXELS_TO_UNITS * pathScale, map),
          screenY(originY + (path[i - 1].y - path[0].y) * PIXELS_TO_UNITS * pathScale, map),
          screenX(originX + (path[i].x - path[0].x) * PIXELS_TO_UNITS * pathScale, map),
          screenY(originY + (path[i].y - path[0].y) * PIXELS_TO_UNITS * pathScale, map));
    }
  }

  if (useLookahead) {
    purePursuitPath(path, count, map, PIXELS_TO_UNITS, pathScale, DRAW_SPEED, PATH_SPEED, marker, status);
  } else {
    pointToPointPath(path, count, map, PIXELS_TO_UNITS, pathScale, DRAW_SPEED, PATH_SPEED, marker, status);
  }
}

void dynamicPath(MarkerState &marker, DriveStatus &status) {
  const float DRAWN_PATH_SCALE = 0.5f;  // Fraction of board-fitted dimensions.
  const PathView path = drawnPathData();
  runPath(path.points, path.count, DRAWN_PATH_SCALE, USE_PURE_PURSUIT, marker, status);
}

void imagePath(MarkerState &marker, DriveStatus &status) {
  const float IMAGE_PATH_SCALE = 0.65f;  // Fraction of board-fitted dimensions.
  const PathView path = imagePathData();
  runPath(path.points, path.count, IMAGE_PATH_SCALE, USE_PURE_PURSUIT, marker, status);
}


int selectedMode = 0;
bool selectionConfirmed = false;

void printModeMenu() {
  Brain.Screen.clearScreen();
  Brain.Screen.setCursor(1, 1);
  Brain.Screen.print("SELECT MODE");
  Brain.Screen.newLine();

  if (selectedMode == 0) {
    Brain.Screen.print("[PRESET SHAPES]");
    Brain.Screen.newLine();
    Brain.Screen.print(" DYNAMIC");
  } else {
    Brain.Screen.print(" PRESET SHAPES");
    Brain.Screen.newLine();
    Brain.Screen.print("[DYNAMIC]");
  }

  Brain.Screen.newLine();
  if (selectionConfirmed) {
    Brain.Screen.print("CONFIRMED");
  } else {
    Brain.Screen.print("PRESS CHECK");
  }
}

int pre_shape_selection = 0;
bool shape_selected = false;

void displayShapes() {
  while (!shape_selected) {
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("SELECT SHAPE");
    Brain.Screen.newLine();

    if (pre_shape_selection == 0) {
      Brain.Screen.print("[SQUARE]");
    } else {
      Brain.Screen.print(" SQUARE");
    }
    Brain.Screen.newLine();

    if (pre_shape_selection == 1) {
      Brain.Screen.print("[CIRCLE]");
    } else {
      Brain.Screen.print(" CIRCLE");
    }
    Brain.Screen.newLine();

    if (pre_shape_selection == 2) {
      Brain.Screen.print("[TRIANGLE]");
    } else {
      Brain.Screen.print(" TRIANGLE");
    }
    Brain.Screen.newLine();

    while (!Brain.buttonLeft.pressing() &&
           !Brain.buttonRight.pressing() &&
           !Brain.buttonCheck.pressing()) {
      wait(20, msec);
    }

    if (Brain.buttonLeft.pressing()) {
      pre_shape_selection--;
      if (pre_shape_selection < 0) {
        pre_shape_selection = 2;
      }
      while (Brain.buttonLeft.pressing()) {
        wait(20, msec);
      }
    }

    if (Brain.buttonRight.pressing()) {
      pre_shape_selection++;
      if (pre_shape_selection > 2) {
        pre_shape_selection = 0;
      }
      while (Brain.buttonRight.pressing()) {
        wait(20, msec);
      }
    }

    if (Brain.buttonCheck.pressing()) {
      shape_selected = true;
      while (Brain.buttonCheck.pressing()) {
        wait(20, msec);
      }
    }
  }

  Brain.Screen.clearScreen();
  Brain.Screen.setCursor(1, 1);
  if (pre_shape_selection == 0) {
    Brain.Screen.print("SQUARE");
  } else if (pre_shape_selection == 1) {
    Brain.Screen.print("CIRCLE");
  } else {
    Brain.Screen.print("TRIANGLE");
  }
  Brain.Screen.newLine();
  Brain.Screen.print("CONFIRMED");
}

int dynamic_selection = 0;
bool dynamic_selected = false;

void displayDynamicMenu() {
  while (!dynamic_selected) {
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("SELECT PATH");
    Brain.Screen.newLine();

    if (dynamic_selection == 0) {
      Brain.Screen.print("[DRAWN]");
      Brain.Screen.newLine();
      Brain.Screen.print(" IMAGE");
    } else {
      Brain.Screen.print(" DRAWN");
      Brain.Screen.newLine();
      Brain.Screen.print("[IMAGE]");
    }
    Brain.Screen.newLine();
    Brain.Screen.print("PRESS CHECK");

    while (!Brain.buttonLeft.pressing() &&
           !Brain.buttonRight.pressing() &&
           !Brain.buttonCheck.pressing()) {
      wait(20, msec);
    }

    if (Brain.buttonLeft.pressing()) {
      dynamic_selection = 0;
      while (Brain.buttonLeft.pressing()) {
        wait(20, msec);
      }
    }

    if (Brain.buttonRight.pressing()) {
      dynamic_selection = 1;
      while (Brain.buttonRight.pressing()) {
        wait(20, msec);
      }
    }

    if (Brain.buttonCheck.pressing()) {
      dynamic_selected = true;
      while (Brain.buttonCheck.pressing()) {
        wait(20, msec);
      }
    }
  }

  Brain.Screen.clearScreen();
  Brain.Screen.setCursor(1, 1);
  if (dynamic_selection == 0) {
    Brain.Screen.print("DRAWN");
  } else {
    Brain.Screen.print("IMAGE");
  }
  Brain.Screen.newLine();
  Brain.Screen.print("CONFIRMED");
}

float presetScale() {
  const float PRESET_SCALE = 0.4f;
  const float WHITEBOARD_WIDTH = 0;   // cm; 0 = not measured. Keep equal to the ones in runPath
  const float WHITEBOARD_HEIGHT = 0;
  float scale = 1;
  if (WHITEBOARD_WIDTH > 0 && WHITEBOARD_HEIGHT > 0) {
    float minSide = WHITEBOARD_WIDTH < WHITEBOARD_HEIGHT ? WHITEBOARD_WIDTH : WHITEBOARD_HEIGHT;
    scale = minSide / 30.0;
    if (scale > 1) scale = 1;
  }
  return scale * PRESET_SCALE;
}

Pose presetTarget = {0, 0};

void driveHVector(float forwardCm, float lateralCm, int speed, DriveStatus &status) {
  float xs[] = {presetTarget.x, presetTarget.x + forwardCm};
  float ys[] = {presetTarget.y, presetTarget.y + lateralCm};
  presetTarget = {xs[1], ys[1]};
  followSubpath(xs, ys, 2, {0, 0, 1}, false, speed, status);
}

void drawSquare(int speed, DriveStatus &status) {
  float sideCm = 30 * presetScale();
  for(int i = 0; i < 4 && !status.drawingCancelled; i ++) {
    if (i == 0) driveHVector(sideCm, 0, speed, status);
    if (i == 1) driveHVector(0, sideCm, speed, status);
    if (i == 2) driveHVector(-sideCm, 0, speed, status);
    if (i == 3) driveHVector(0, -sideCm, speed, status);
    wait(250, msec);
  }
}

void drawCircle(int speed, DriveStatus &status) {
  float radius = 15 * presetScale();
  //start at the bottom of the circle (furthest back, -x), go up one side and back down the other
  float previousX = -radius;
  float previousY = 0;
  for (int i = 1; i <= 48 && !status.drawingCancelled; i++) {
    float angle = 3.14159 + 2 * 3.14159 * i / 48;
    float x = radius * cos(angle);
    float y = radius * sin(angle);
    driveHVector(x - previousX, y - previousY, speed, status);
    previousX = x;
    previousY = y;
  }
}

void drawTriangle(int speed, DriveStatus &status) {
  float sideCm = 30 * presetScale();
  for(int i = 0; i < 3 && !status.drawingCancelled; i ++) {
    float angle = i * 120 * DEG_TO_RAD;
    driveHVector(sideCm * cos(angle), sideCm * sin(angle), speed, status);
    wait(250, msec);
  }
}

void path_pre_shape(MarkerState &marker, DriveStatus &status) {
  const int DRAW_SPEED = 25;  // marker down; keep equal to the one in runPath
  status.drawingCancelled = false;
  presetTarget = {0, 0};
  resetOdometry(0, 0);
  lowerMarker(marker);

  //Square
  if(pre_shape_selection == 0) {
    drawSquare(DRAW_SPEED, status);
  } 
  //Circle
  else if (pre_shape_selection == 1) {
    drawCircle(DRAW_SPEED, status);

  } 
  //Triangle
  else {
    drawTriangle(DRAW_SPEED, status);
  }

  liftMarker(marker);
}

//lights the touch sensor and waits for a full press-and-release before drawing
void waitForTouchStart() {
  StartTouch.setColor(color::green);
  StartTouch.setBrightness(100);

  Brain.Screen.newLine();
  Brain.Screen.print("TAP TOUCH TO START");

  while (!StartTouch.pressing()) {
    wait(20, msec);
  }
  StartTouch.setColor(color::yellow);
  while (StartTouch.pressing()) {
    wait(20, msec);
  }

  StartTouch.setColor(color::red);
  wait(250, msec);

  //the robot must sit still while the gyro calibrates; its current direction becomes "straight"
  Brain.Screen.clearScreen();
  Brain.Screen.setCursor(1, 1);
  Brain.Screen.print("CALIBRATING");
  Brain.Screen.newLine();
  Brain.Screen.print("DON'T MOVE");
  BrainInertial.calibrate();
  while (BrainInertial.isCalibrating()) {
    wait(20, msec);
  }
  BrainInertial.setRotation(0, degrees);
}

void shutdownRobot(MarkerState &marker, const DriveStatus &status) {
  StartTouch.off();
  DriveMotors.stop(brake);
  HorizontalDrive.stop(brake);
  liftMarker(marker);

  Brain.Screen.clearScreen();
  Brain.Screen.setCursor(1, 1);
  if (status.driveStalled) {
    Brain.Screen.print("DRIVE STALLED");
  } else if (status.drawingCancelled) {
    Brain.Screen.print("DRAWING CANCELLED");
  } else {
    Brain.Screen.print("DRAWING COMPLETE");
  }
  Brain.Screen.newLine();
  Brain.Screen.print("ROBOT SAFE");
}

 public:
int run() {
  MarkerState marker;
  DriveStatus status;
  printModeMenu();

  while (!selectionConfirmed) {
    if (Brain.buttonLeft.pressing()) {
      selectedMode = 0;
      selectionConfirmed = false;
      printModeMenu();
      while (Brain.buttonLeft.pressing()) {
        wait(20, msec);
      }
    }

    if (Brain.buttonRight.pressing()) {
      selectedMode = 1;
      selectionConfirmed = false;
      printModeMenu();
      while (Brain.buttonRight.pressing()) {
        wait(20, msec);
      }
    }

    if (Brain.buttonCheck.pressing()) {
      selectionConfirmed = true;
      printModeMenu();
      while (Brain.buttonCheck.pressing()) {
        wait(20, msec);
      }
    }

    wait(20, msec);
  }
  if (selectedMode == 0) {
    Brain.Screen.clearScreen();
    displayShapes();
    waitForTouchStart();
    path_pre_shape(marker, status);

  } else {
    Brain.Screen.clearScreen();
    displayDynamicMenu();
    waitForTouchStart();
    if (dynamic_selection == 0) {
      dynamicPath(marker, status);
    } else {
      imagePath(marker, status);
    }
  }
  shutdownRobot(marker, status);
  return 0;
}

};

int main() {
  WhiteboardRobot robot;
  return robot.run();
}
