/*----------------------------------------------------------------------------------------*/
/*                                                                                        */                                                              
/*    Project:          Base Robot With Sensors                                           */
/*    Module:           main.cpp                                                          */
/*    Author:           VEX                                                               */
/*    Created:          Fri Aug 05 2022                                                   */
/*    Description:      Base IQ Gen 2 robot with controls and with sensors                */
/*                                                                                        */                                                              
/*    Configuration:    BaseBot with Sensors (Drivetrain 2-motor, Inertial)               */
/*                      Left Motor in Port 1                                              */
/*                      Right Motor in Port 6                                             */
/*                      TouchLED in Port 2                                                */
/*                      Optical Sensor in Port 3                                          */
/*                      Distance Sensor in Port 7                                         */
/*                      Bumper in Port 8                                                  */
/*                                                                                        */                                                              
/*----------------------------------------------------------------------------------------*/

// Include the IQ Library
#include "path_data.h"
#include "image_path_data.h"
#include "vex.h"

// Allows for easier use of the VEX Library
using namespace vex;

// Brain should be defined by default
brain Brain;

// Robot configuration code.
inertial BrainInertial = inertial();
motor LeftDrive = motor(PORT1, 1, false);
motor RightDrive = motor(PORT6, 1, true);

motor_group DriveMotors = motor_group(LeftDrive, RightDrive);

touchled TouchLED2 = touchled(PORT2);
optical Optical3 = optical(PORT3);
distance Distance7 = distance(PORT7);
bumper Bumper8 = bumper(PORT8);

//100 pixels on screen = 50 units of distance on floor (0.5cm per pixel rn):
const float PIXELS_TO_UNITS = 0.1;
const int PATH_SPEED = 50;
const int TURN_SPEED = 20;


void rotateRobot(int angle, int speed){
  if (angle > 2 || angle < -2) {
    BrainInertial.setRotation(0, degrees);

    if (angle > 10) {
      LeftDrive.spin(forward, speed, percent);
      RightDrive.spin(reverse, speed, percent);

      while (BrainInertial.rotation(degrees) < angle - 10) {
        wait(20, msec);
      }
    } else if (angle < -10) {
      LeftDrive.spin(reverse, speed, percent);
      RightDrive.spin(forward, speed, percent);

      while (BrainInertial.rotation(degrees) > angle + 10) {
        wait(20, msec);
      }
    }

    DriveMotors.stop(brake);
    wait(200, msec);

    while (BrainInertial.rotation(degrees) < angle - 2 ||
           BrainInertial.rotation(degrees) > angle + 2) {
      if (BrainInertial.rotation(degrees) < angle - 2) {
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

void dynamicPath() {
  int minX = ROBOT_PATH[0].x;
  int maxX = ROBOT_PATH[0].x;
  int minY = ROBOT_PATH[0].y;
  int maxY = ROBOT_PATH[0].y;

  for (int i = 1; i < PATH_POINTS_COUNT; i++) {
    if (ROBOT_PATH[i].x < minX) {
      minX = ROBOT_PATH[i].x;
    }
    if (ROBOT_PATH[i].x > maxX) {
      maxX = ROBOT_PATH[i].x;
    }
    if (ROBOT_PATH[i].y < minY) {
      minY = ROBOT_PATH[i].y;
    }
    if (ROBOT_PATH[i].y > maxY) {
      maxY = ROBOT_PATH[i].y;
    }
  }

  int pathWidth = maxX - minX;
  int pathHeight = maxY - minY;
  if (pathWidth == 0) {
    pathWidth = 1;
  }
  if (pathHeight == 0) {
    pathHeight = 1;
  }
  
  //scale drawing to screen
  float scaleX = 150.0 / pathWidth;
  float scaleY = 98.0 / pathHeight;
  float screenScale = scaleX;
  if (scaleY < scaleX) {
    screenScale = scaleY;
  }

  Brain.Screen.clearScreen(color::black);
  Brain.Screen.setPenWidth(2);
  Brain.Screen.setPenColor("#404040");

  //draw grey path
  for (int i = 1; i < PATH_POINTS_COUNT; i++) {
    if (ROBOT_PATH[i - 1].stroke == ROBOT_PATH[i].stroke) {
      int x1 = 5 + (ROBOT_PATH[i - 1].x - minX) * screenScale;
      int y1 = 5 + (ROBOT_PATH[i - 1].y - minY) * screenScale;
      int x2 = 5 + (ROBOT_PATH[i].x - minX) * screenScale;
      int y2 = 5 + (ROBOT_PATH[i].y - minY) * screenScale;
      Brain.Screen.drawLine(x1, y1, x2, y2);
    }
  }

  float currentHeading = 0;

  for (int i = 1; i < PATH_POINTS_COUNT; i++) {
    PathPoint prev = ROBOT_PATH[i-1];
    PathPoint curr = ROBOT_PATH[i];

    float dx = curr.x - prev.x;
    float dy = curr.y - prev.y;
    float pixelDistance = sqrt(dx * dx + dy * dy);

    //ignore duplicate points
    if (pixelDistance >= 1) {
      //use atan2 for relative heading
      float targetHeading = atan2(dy, dx) * 180.0 / 3.14159;
      float turnAngle = targetHeading - currentHeading;
      
      //find shortest turn
      while (turnAngle > 180) {
        turnAngle -= 360;
      }
      while (turnAngle < -180) {
        turnAngle += 360;
      }

      rotateRobot(turnAngle, TURN_SPEED);
      currentHeading = targetHeading;

      float distanceCm = pixelDistance * PIXELS_TO_UNITS;
      float targetDegrees = distanceCm * 18;

      drivePathSegment(targetDegrees);
      if (prev.stroke == curr.stroke) {
        Brain.Screen.setPenColor(color::white);
        int x1 = 5 + (prev.x - minX) * screenScale;
        int y1 = 5 + (prev.y - minY) * screenScale;
        int x2 = 5 + (curr.x - minX) * screenScale;
        int y2 = 5 + (curr.y - minY) * screenScale;
        Brain.Screen.drawLine(x1, y1, x2, y2);
      }

    }
  }
  DriveMotors.stop(brake);
}

void imagePath() {
  int minX = IMAGE_PATH[0].x;
  int maxX = IMAGE_PATH[0].x;
  int minY = IMAGE_PATH[0].y;
  int maxY = IMAGE_PATH[0].y;

  for (int i = 1; i < IMAGE_PATH_POINTS_COUNT; i++) {
    if (IMAGE_PATH[i].x < minX) {
      minX = IMAGE_PATH[i].x;
    }
    if (IMAGE_PATH[i].x > maxX) {
      maxX = IMAGE_PATH[i].x;
    }
    if (IMAGE_PATH[i].y < minY) {
      minY = IMAGE_PATH[i].y;
    }
    if (IMAGE_PATH[i].y > maxY) {
      maxY = IMAGE_PATH[i].y;
    }
  }

  int pathWidth = maxX - minX;
  int pathHeight = maxY - minY;
  if (pathWidth == 0) {
    pathWidth = 1;
  }
  if (pathHeight == 0) {
    pathHeight = 1;
  }
  
  //scale drawing to screen
  float scaleX = 150.0 / pathWidth;
  float scaleY = 98.0 / pathHeight;
  float screenScale = scaleX;
  if (scaleY < scaleX) {
    screenScale = scaleY;
  }

  Brain.Screen.clearScreen(color::black);
  Brain.Screen.setPenWidth(2);
  Brain.Screen.setPenColor("#404040");

  //draw grey path
  for (int i = 1; i < IMAGE_PATH_POINTS_COUNT; i++) {
    if (IMAGE_PATH[i - 1].stroke == IMAGE_PATH[i].stroke) {
      int x1 = 5 + (IMAGE_PATH[i - 1].x - minX) * screenScale;
      int y1 = 5 + (IMAGE_PATH[i - 1].y - minY) * screenScale;
      int x2 = 5 + (IMAGE_PATH[i].x - minX) * screenScale;
      int y2 = 5 + (IMAGE_PATH[i].y - minY) * screenScale;
      Brain.Screen.drawLine(x1, y1, x2, y2);
    }
  }

  float currentHeading = 0;

  for (int i = 1; i < IMAGE_PATH_POINTS_COUNT; i++) {
    ImagePathPoint prev = IMAGE_PATH[i-1];
    ImagePathPoint curr = IMAGE_PATH[i];

    float dx = curr.x - prev.x;
    float dy = curr.y - prev.y;
    float pixelDistance = sqrt(dx * dx + dy * dy);

    //ignore duplicate points
    if (pixelDistance >= 1) {
      //use atan2 for relative heading
      float targetHeading = atan2(dy, dx) * 180.0 / 3.14159;
      float turnAngle = targetHeading - currentHeading;
      
      //find shortest turn
      while (turnAngle > 180) {
        turnAngle -= 360;
      }
      while (turnAngle < -180) {
        turnAngle += 360;
      }

      rotateRobot(turnAngle, TURN_SPEED);
      currentHeading = targetHeading;

      float distanceCm = pixelDistance * PIXELS_TO_UNITS;
      float targetDegrees = distanceCm * 18;

      drivePathSegment(targetDegrees);
      if (prev.stroke == curr.stroke) {
        Brain.Screen.setPenColor(color::white);
        int x1 = 5 + (prev.x - minX) * screenScale;
        int y1 = 5 + (prev.y - minY) * screenScale;
        int x2 = 5 + (curr.x - minX) * screenScale;
        int y2 = 5 + (curr.y - minY) * screenScale;
        Brain.Screen.drawLine(x1, y1, x2, y2);
      }
    }
  }
  DriveMotors.stop(brake);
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




void drawSquare(int speed){
  for(int i = 0; i < 4; i ++) {
    DriveMotors.resetPosition();
    DriveMotors.spin(forward, speed, percent);
    while (LeftDrive.position(degrees) < 540) {
      wait(20, msec);
    }
    DriveMotors.stop(brake);
    wait(250, msec);
    rotateRobot(90, 20);
    wait(250, msec);
  }
}

void drawCircle(int speed){
  BrainInertial.setRotation(0, degrees);
  LeftDrive.spin(forward, speed, percent);
  RightDrive.spin(forward, speed / 2, percent);

  while (BrainInertial.rotation(degrees) < 360) {
    wait(20, msec);
  }

  DriveMotors.stop(brake);
}

void drawTriangle(int speed){
  for(int i = 0; i < 3; i ++) {
    DriveMotors.resetPosition();
    DriveMotors.spin(forward, speed, percent);
    while (LeftDrive.position(degrees) < 540) {
      wait(20, msec);
    }
    DriveMotors.stop(brake);
    wait(250, msec);
    rotateRobot(120, 20);
    wait(250, msec);
  }
}

void path_pre_shape() {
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
    path_pre_shape();

  } else {
    dynamicPath();
  }
}
