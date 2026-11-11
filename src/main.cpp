/*----------------------------------------------------------------------------------------*/
/*                                                                                        */                                                              
/*    Project:          Base Robot With Sensors                                           */
/*    Module:           main.cpp                                                          */
/*    Author:           VEX                                                               */
/*    Created:          Fri Aug 05 2022                                                   */
/*    Description:      Base IQ Gen 2 robot with controls and with sensors                */
/*                                                                                        */                                                              
/*    Configuration:    BaseBot with Sensors (Drivetrain 2-motor, Inertial)               */
/*                      Inertial Sensor (Brain Internal)                                  */
/*                      Marker Motor in Port 2                                            */
/*                      Bumper in Port 6                                                  */
/*                      Left Motor in Port 7                                              */
/*                      Optical Sensor in Port 9                                          */
/*                      Right Motor in Port 10                                            */
/*                                                                                        */                                                              
/*----------------------------------------------------------------------------------------*/

// Include the IQ Library
#include "path_data.h"
#include "image_path_data.h"
#include "vex.h"

using namespace vex;

brain Brain;

inertial BrainInertial = inertial();
motor LeftDrive = motor(PORT6, 1, false);
motor RightDrive = motor(PORT3, 1, true);

motor_group DriveMotors = motor_group(LeftDrive, RightDrive);

motor MarkerMotor = motor(PORT7, 1, false);
distance Distance12 = distance(PORT12);
optical Optical9 = optical(PORT5);

const float PIXELS_TO_UNITS = 0.1;
const int PATH_SPEED = 50;
const int TURN_SPEED = 20;

double WHITEBOARD_WIDTH = 0;
double WHITEBOARD_HEIGHT = 0;
float PATH_SCALE = 1;

//marker tuning
const int MARKER_DOWN_SPEED = 10;
const int MARKER_UP_SPEED = 50;
const float MARKER_LIFT_DEGREES = 90;   //how far above the contact point to lift
const float MARKER_STALL_DEGREES = 2;   //moving less than this in 100ms = touching the board
const int MARKER_TIMEOUT_MSEC = 2000;

bool markerIsDown = false;
float markerContactPosition = 0;

//drives the marker down until it stalls on the board, then stops the motor
void lowerMarker() {
  if (markerIsDown) {
    return;
  }

  MarkerMotor.setVelocity(MARKER_DOWN_SPEED, percent);
  MarkerMotor.spin(forward);
  //let it get moving before checking for a stall
  wait(150, msec);

  float lastPosition = MarkerMotor.position(degrees);
  int elapsed = 150;
  while (elapsed < MARKER_TIMEOUT_MSEC) {
    wait(100, msec);
    elapsed += 100;
    float position = MarkerMotor.position(degrees);
    if (fabs(position - lastPosition) < MARKER_STALL_DEGREES) {
      break;
    }
    lastPosition = position;
  }

  markerContactPosition = MarkerMotor.position(degrees);
  MarkerMotor.stop(brake);
  markerIsDown = true;
}

void liftMarker() {
  if (!markerIsDown) {
    return;
  }

  MarkerMotor.setVelocity(MARKER_UP_SPEED, percent);
  MarkerMotor.spin(reverse);

  int elapsed = 0;
  while (MarkerMotor.position(degrees) > markerContactPosition - MARKER_LIFT_DEGREES &&
         elapsed < MARKER_TIMEOUT_MSEC) {
    wait(20, msec);
    elapsed += 20;
  }

  MarkerMotor.stop(brake);
  markerIsDown = false;
}


//set false to go back to the old turn-then-drive-straight behaviour
const bool USE_PURE_PURSUIT = true;

//pure pursuit tuning
const float DEGREES_PER_CM = 18.0;       //motor degrees per cm of travel (200mm wheel)
const float TRACK_WIDTH_CM = 16.0;       //distance between left and right wheels, measure this
const float LOOKAHEAD_CM = 5.0;          //bigger = smoother but cuts corners more
const float MIN_POINT_SPACING_CM = 0.5;  //drop points closer than this
const float CORNER_ANGLE_DEG = 50.0;     //sharper than this: stop and turn in place
const float TURN_IN_PLACE_DEG = 20.0;    //heading error before a subpath that needs a point turn
const float END_TOLERANCE_CM = 0.5;
const int MIN_PATH_SPEED = 12;
const float SLOW_DOWN_GAIN = 6.0;        //percent per cm left near the end of a subpath
const int MAX_STROKE_POINTS = 600;

const float DEG_TO_RAD = 3.14159 / 180.0;


void rotateRobot(float angle, int speed){
  if (angle > 2 || angle < -2) {
    //turn relative to the current rotation so odometry heading isn't reset
    float target = BrainInertial.rotation(degrees) + angle;

    if (angle > 10) {
      LeftDrive.spin(forward, speed, percent);
      RightDrive.spin(reverse, speed, percent);

      while (BrainInertial.rotation(degrees) < target - 10) {
        wait(20, msec);
      }
    } else if (angle < -10) {
      LeftDrive.spin(reverse, speed, percent);
      RightDrive.spin(forward, speed, percent);

      while (BrainInertial.rotation(degrees) > target + 10) {
        wait(20, msec);
      }
    }

    DriveMotors.stop(brake);
    wait(200, msec);

    while (BrainInertial.rotation(degrees) < target - 2 ||
           BrainInertial.rotation(degrees) > target + 2) {
      if (BrainInertial.rotation(degrees) < target - 2) {
        LeftDrive.spin(forward, 8, percent);
        RightDrive.spin(reverse, 8, percent);
      } else {
        LeftDrive.spin(reverse, 8, percent);
        RightDrive.spin(forward, 8, percent);
      }
      wait(20, msec);
    }

    DriveMotors.stop(brake);
  }
}

void drivePathSegment(float targetDegrees) {
  float slowDownPoint = targetDegrees - 30;
  if (slowDownPoint < 0) {
    slowDownPoint = targetDegrees / 2;
  }

  DriveMotors.resetPosition();
  DriveMotors.spin(forward, PATH_SPEED, percent);

  while (LeftDrive.position(degrees) < slowDownPoint) {
    wait(20, msec);
  }

  DriveMotors.spin(forward, 10, percent);
  while (LeftDrive.position(degrees) < targetDegrees) {
    wait(20, msec);
  }
}


//path frame: x right, y down (same as the image), heading in degrees
//clockwise from +x, which matches the inertial sensor's rotation direction
struct Pose {
  float x;
  float y;
  float heading;
};

Pose robotPose = {0, 0, 0};
float lastLeftDegrees = 0;
float lastRightDegrees = 0;
float odometryHeadingOffset = 0;

void resetOdometry(float x, float y, float heading = 0) {
  BrainInertial.setRotation(0, degrees);
  odometryHeadingOffset = heading;
  robotPose = {x, y, heading};
  lastLeftDegrees = LeftDrive.position(degrees);
  lastRightDegrees = RightDrive.position(degrees);
}

void updateOdometry() {
  float left = LeftDrive.position(degrees);
  float right = RightDrive.position(degrees);
  float distanceCm = ((left - lastLeftDegrees) + (right - lastRightDegrees)) / 2.0 / DEGREES_PER_CM;
  lastLeftDegrees = left;
  lastRightDegrees = right;

  float newHeading = odometryHeadingOffset + BrainInertial.rotation(degrees);
  //integrate along the average heading over this step
  float midHeading = (robotPose.heading + newHeading) / 2.0 * DEG_TO_RAD;
  robotPose.x += distanceCm * cos(midHeading);
  robotPose.y += distanceCm * sin(midHeading);
  robotPose.heading = newHeading;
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

float headingErrorTo(float x, float y) {
  float targetHeading = atan2(y - robotPose.y, x - robotPose.x) / DEG_TO_RAD;
  return wrapAngle(targetHeading - robotPose.heading);
}

//finds where the lookahead circle crosses the path, never moving backwards.
//progress is a fractional segment index (2.5 = halfway along segment 2)
bool findLookahead(const float *xs, const float *ys, int count, float &progress,
                   float &lookX, float &lookY) {
  for (int i = (int)progress; i < count - 1; i++) {
    float dx = xs[i + 1] - xs[i];
    float dy = ys[i + 1] - ys[i];
    float fx = xs[i] - robotPose.x;
    float fy = ys[i] - robotPose.y;

    float a = dx * dx + dy * dy;
    float b = 2 * (fx * dx + fy * dy);
    float c = fx * fx + fy * fy - LOOKAHEAD_CM * LOOKAHEAD_CM;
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
void followSubpath(const float *xs, const float *ys, int count) {
  if (count < 2) {
    return;
  }

  //pure pursuit can't recover from facing the wrong way, so point turn first
  float startError = headingErrorTo(xs[1], ys[1]);
  if (startError > TURN_IN_PLACE_DEG || startError < -TURN_IN_PLACE_DEG) {
    rotateRobot(startError, TURN_SPEED);
    updateOdometry();
  }

  float endX = xs[count - 1];
  float endY = ys[count - 1];
  float lastDx = endX - xs[count - 2];
  float lastDy = endY - ys[count - 2];

  float progress = 0;
  float lookX = xs[1];
  float lookY = ys[1];

  while (true) {
    updateOdometry();
    float toEndX = endX - robotPose.x;
    float toEndY = endY - robotPose.y;
    float distanceToEnd = sqrt(toEndX * toEndX + toEndY * toEndY);

    if (distanceToEnd < END_TOLERANCE_CM) {
      break;
    }
    //on the last segment and already past the end point
    if (progress >= count - 2 && toEndX * lastDx + toEndY * lastDy < 0) {
      break;
    }

    if (distanceToEnd < LOOKAHEAD_CM) {
      lookX = endX;
      lookY = endY;
      progress = count - 1;
    } else {
      //if the circle misses the path, keep chasing the last lookahead point
      findLookahead(xs, ys, count, progress, lookX, lookY);
    }

    //sideways offset of the lookahead point in the robot's frame (+ = right)
    float headingRad = robotPose.heading * DEG_TO_RAD;
    float dx = lookX - robotPose.x;
    float dy = lookY - robotPose.y;
    float lateral = -dx * sin(headingRad) + dy * cos(headingRad);
    float lookDistanceSq = dx * dx + dy * dy;
    if (lookDistanceSq < 0.0001) {
      lookDistanceSq = 0.0001;
    }
    float curvature = 2 * lateral / lookDistanceSq;

    float speed = MIN_PATH_SPEED + distanceToEnd * SLOW_DOWN_GAIN;
    if (speed > PATH_SPEED) {
      speed = PATH_SPEED;
    }

    float leftSpeed = speed * (1 + curvature * TRACK_WIDTH_CM / 2);
    float rightSpeed = speed * (1 - curvature * TRACK_WIDTH_CM / 2);

    //keep the left/right ratio if either side would saturate
    float largest = fabs(leftSpeed);
    if (fabs(rightSpeed) > largest) {
      largest = fabs(rightSpeed);
    }
    if (largest > 100) {
      leftSpeed = leftSpeed * 100 / largest;
      rightSpeed = rightSpeed * 100 / largest;
    }

    LeftDrive.spin(forward, leftSpeed, percent);
    RightDrive.spin(forward, rightSpeed, percent);
    wait(20, msec);
  }

  DriveMotors.stop(brake);
  updateOdometry();
}

//turn angle at point i between segment (i-1 -> i) and (i -> i+1)
float cornerAngle(const float *xs, const float *ys, int i) {
  float inHeading = atan2(ys[i] - ys[i - 1], xs[i] - xs[i - 1]) / DEG_TO_RAD;
  float outHeading = atan2(ys[i + 1] - ys[i], xs[i + 1] - xs[i]) / DEG_TO_RAD;
  return fabs(wrapAngle(outHeading - inHeading));
}

template <typename Point>
void purePursuitPath(const Point *path, int count) {
  static float xs[MAX_STROKE_POINTS];
  static float ys[MAX_STROKE_POINTS];

  //robot starts on the first point facing +x
  float originX = path[0].x * PIXELS_TO_UNITS;
  float originY = path[0].y * PIXELS_TO_UNITS;
  resetOdometry(originX, originY);

  int i = 0;
  while (i < count) {
    //collect one stroke in cm, dropping near-duplicate points
    int stroke = path[i].stroke;
    int n = 0;
    while (i < count && path[i].stroke == stroke) {
      float x = originX + (path[i].x - path[0].x) * PIXELS_TO_UNITS * PATH_SCALE;
      float y = originY + (path[i].y - path[0].y) * PIXELS_TO_UNITS * PATH_SCALE;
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
    float gapX = xs[0] - robotPose.x;
    float gapY = ys[0] - robotPose.y;
    if (sqrt(gapX * gapX + gapY * gapY) > END_TOLERANCE_CM) {
      liftMarker();
      float transitX[2] = {robotPose.x, xs[0]};
      float transitY[2] = {robotPose.y, ys[0]};
      followSubpath(transitX, transitY, 2);
    }

    lowerMarker();

    //split the stroke at sharp corners so the robot stops and pivots there
    int start = 0;
    for (int j = 1; j < n; j++) {
      if (j == n - 1 || cornerAngle(xs, ys, j) > CORNER_ANGLE_DEG) {
        followSubpath(xs + start, ys + start, j - start + 1);
        start = j;
      }
    }
    liftMarker();
  }
  DriveMotors.stop(brake);
}

template <typename Point>
void pointToPointPath(const Point *path, int count) {
  float currentHeading = 0;

  BrainInertial.setRotation(0, degrees);
  for (int i = 1; i < count; i++) {
    Point prev = path[i - 1];
    Point curr = path[i];

    float dx = curr.x - prev.x;
    float dy = curr.y - prev.y;
    float pixelDistance = sqrt(dx * dx + dy * dy);
    bool drawing = prev.stroke == curr.stroke;

    //marker up when moving between strokes
    if (drawing) {
      lowerMarker();
    } else {
      liftMarker();
    }

    //ignore duplicate points
    if (pixelDistance >= 1) {
      //use atan2 for relative heading
      float targetHeading = atan2(dy, dx) * 180.0 / 3.14159;
      float turnAngle = wrapAngle(targetHeading - currentHeading);

      rotateRobot(turnAngle, TURN_SPEED);
      currentHeading = targetHeading;

      float distanceCm = pixelDistance * PIXELS_TO_UNITS * PATH_SCALE;
      float targetDegrees = distanceCm * DEGREES_PER_CM;

      drivePathSegment(targetDegrees);
    }
  }
  DriveMotors.stop(brake);
  liftMarker();
}

template <typename Point>
void runPath(const Point *path, int count) {
  PATH_SCALE = 1;
  if (WHITEBOARD_WIDTH > 0 && WHITEBOARD_HEIGHT > 0) {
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
    float scaleX = WHITEBOARD_WIDTH / pathWidth;
    float scaleY = WHITEBOARD_HEIGHT / pathHeight;
    PATH_SCALE = scaleX < scaleY ? scaleX : scaleY;
    if (PATH_SCALE > 1) PATH_SCALE = 1;
  }

  Brain.Screen.clearScreen();

  if (USE_PURE_PURSUIT) {
    purePursuitPath(path, count);
  } else {
    pointToPointPath(path, count);
  }
}

void dynamicPath() {
  runPath(ROBOT_PATH, PATH_POINTS_COUNT);
}

void imagePath() {
  runPath(IMAGE_PATH, IMAGE_PATH_POINTS_COUNT);
}


void calibrateDrivetrain() {
  wait(200, msec);
  Brain.Screen.print("Calibrating");
  Brain.Screen.newLine();
  Brain.Screen.print("Inertial");
  BrainInertial.calibrate();
  while (BrainInertial.isCalibrating()) {
    wait(25, msec);
  }

  // Clears the screen and returns the cursor to row 1, column 1.
  Brain.Screen.clearScreen();
  Brain.Screen.setCursor(1, 1);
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




float presetScale() {
  float scale = 1;
  if (WHITEBOARD_WIDTH > 0 && WHITEBOARD_HEIGHT > 0) {
    float minSide = WHITEBOARD_WIDTH < WHITEBOARD_HEIGHT ? WHITEBOARD_WIDTH : WHITEBOARD_HEIGHT;
    scale = minSide / 30.0;
    if (scale > 1) scale = 1;
  }
  return scale;
}

void drawSquare(int speed){
  float sideDegrees = 540 * presetScale();
  for(int i = 0; i < 4; i ++) {
    DriveMotors.resetPosition();
    DriveMotors.spin(forward, speed, percent);
    while (LeftDrive.position(degrees) < sideDegrees) {
      wait(20, msec);
    }
    DriveMotors.stop(brake);
    wait(250, msec);
    if (i < 3) {
      rotateRobot(90, 20);
      wait(250, msec);
    }
  }
}

void drawCircle(int speed){
  float radius = 15 * presetScale();
  float innerSpeed = 0;
  if (radius > TRACK_WIDTH_CM / 2.0) {
    innerSpeed = speed * (radius - TRACK_WIDTH_CM / 2.0) /
                 (radius + TRACK_WIDTH_CM / 2.0);
  }
  BrainInertial.setRotation(0, degrees);
  LeftDrive.spin(forward, speed, percent);
  RightDrive.spin(forward, innerSpeed, percent);

  while (BrainInertial.rotation(degrees) < 360) {
    wait(20, msec);
  }

  DriveMotors.stop(brake);
}

void drawTriangle(int speed){
  float sideDegrees = 540 * presetScale();
  for(int i = 0; i < 3; i ++) {
    DriveMotors.resetPosition();
    DriveMotors.spin(forward, speed, percent);
    while (LeftDrive.position(degrees) < sideDegrees) {
      wait(20, msec);
    }
    DriveMotors.stop(brake);
    wait(250, msec);
    if (i < 2) {
      rotateRobot(120, 20);
      wait(250, msec);
    }
  }
}

void path_pre_shape() {
  BrainInertial.setRotation(0, degrees);
  lowerMarker();

  //Square
  if(pre_shape_selection == 0) {
    drawSquare(50);
  } 
  //Circle
  else if (pre_shape_selection == 1) {
    drawCircle(50);

  } 
  //Triangle
  else {
    drawTriangle(50);
  }

  liftMarker();
}

void calibrateDimensions() {
  for(int i = 0; i <= 3; i++) {
    DriveMotors.resetPosition();
    DriveMotors.spin(forward, 40, percent);
    while(Distance12.objectDistance(inches) < 0.3) {
      wait(10,msec);
    }
    DriveMotors.stop(brake);

    float leftDeg = LeftDrive.position(degrees);
    float rightDeg = RightDrive.position(degrees);
    float legCm = ((leftDeg + rightDeg) / 2.0) / DEGREES_PER_CM;
    if (i == 0) {
      WHITEBOARD_WIDTH = legCm;
    }
    if (i == 1) {
      WHITEBOARD_HEIGHT = legCm;
    }

    rotateRobot(90, 20);
    DriveMotors.stop(brake);
  }
}

int main() {
  calibrateDrivetrain();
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
    calibrateDimensions();
    path_pre_shape();

  } else {
    calibrateDimensions();
    dynamicPath();
  }
}
