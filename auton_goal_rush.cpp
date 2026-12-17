// Goal rush elimination autonomous, red side (Mar 2025).
// Transcribed from the team's VEX Programming Notebook (High Stakes, 2025). The original
// project files were lost, so this is an excerpt as printed there: project scaffolding
// (motor/sensor definitions, helper functions) and some closing braces are not included.

double startTime;
const double START_ANGLE = 0.0; // M_PI/2.0
double currX = 00.00;           // depends on start position
double currY = 00.00;           // depends on start position
double targetX = currX;
double targetY = currY;
double targetDist = 0;
double disableHorizontalWheel = false;
double targetAngle = START_ANGLE;
double maxPower = 12.0;
double distanceFromFront = 0;
bool isRobotDone = true;
int isFacingAway = 0;
int turnDirection = 0;
double matchRunTime = 17;
double forwardTarget;
double targetTurnAngle;
double forwardError;
double kP = 0.91; // THIS IS THE CONSTANT OF PROPORTION FOR THE FORWARD PID TASK
// CONSTANTS WITHOUT MOGO 0.91 for anything above 15in, 1.1 for 10-15in, 1.2 for 5in, 1.5 for 2.5in
double TkP = 10.8; // THIS IS THE CONSTANT OF PROPORTION FOR THE TURN PID TASK
// CONSTANTS WITHOUT MOGO 12.5 for 180, 12.7 for 150, 12.4 for 120, 13.0 for 90, 14.5 for 60, 16 for 30
// CONSTANTS WITH MOGO 10.25 for 180, 10.8 for 150, 11.2 for 120, 11.5 for 90, 12.7 for 60, 14.3 for 30
double currAngle;
double toDegrees(double radians);
double toRadians(double degrees);
double findMinAngleDiff(double angle1, double angle2);
double distanceToPoint(double x, double y);
double angleToPoint(double x, double y);
double getCurvature(double poseX, double poseY);
double verticalDrivePosition();
double horizontalDrivePosition();
double currentHeading();
int colorSort();
int odometry();
int moveForward();
int moveBackward();
int turnToTarget();
int turnAwayFromTarget();
void waitFor(double seconds);
void stopDrive();
void setDriveSpeed(double leftSpeed, double rightSpeed);
int displayPosition();
void autonomous(void) {
  // Initializing Robot Configuration.DO NOT REMOVE!
  vexcodeInit();
  task display = task(displayPosition);
  task Odom = task(odometry);
  task move = task(moveToPoint);
  /*
  thread drivebase = thread(Drivetrain);
  thread mogoScoring = thread(Conveyor);
  thread wallStakeScoring = thread(WallStakes);
  thread mogoPossession = thread(MogoMech);
  */
  startTime = Brain.Timer.value();
  driveLeftFront.setPosition(0, degrees);
  driveLeftBottom.setPosition(0, degrees);
  driveLeftTop.setPosition(0, degrees);
  driveRightFront.setPosition(0, degrees);
  driveRightBottom.setPosition(0, degrees);
  driveRightTop.setPosition(0, degrees);
  VerticalWheel.setPosition(0, degrees);
  HorizontalWheel.setPosition(0, degrees);
  // Gyro.setRotation(20, degrees);
  Gyro.setRotation(23, degrees);
  /*
  driveLeftFront.setStopping(hold);
  driveLeftBottom.setStopping(hold);
  driveLeftTop.setStopping(hold);
  driveRightFront.setStopping(hold);
  driveRightBottom.setStopping(hold);
  driveRightTop.setStopping(hold);
  ladybrown.setStopping(coast);
  */
  // Gyro.calibrate();
  // waitFor(2.0);
  kP = 0.91;
  forwardTarget = distanceToPoint(38, -15);
  move = task(moveForward);
  waitFor(0.2);
  Stealer.set(true);
  waitFor(0.2);
  Intake.spin(forward, 12.0, voltageUnits : : volt);
  waitFor(0.45);
  Intake.stop();
  waitFor(0.1);
  move.stop();
  stopDrive();
  kP = 1.3;
  forwardTarget = -distanceToPoint(20, -7);
  move = task(moveForward);
  waitFor(0.6);
  Stealer.set(false);
  waitFor(0.2);
  move.stop();
  stopDrive();
  waitFor(0.2);
  /*
  kP = 1.6;
  forwardTarget = -3;
  move = task(moveForward);
  waitFor(0.2);
  move.stop();
  stopDrive();
  */
  TkP = 10.5;
  targetTurnAngle = toRadians(170);
  move = task(turnToTarget);
  waitFor(0.7);
  move.stop();
  stopDrive();
  waitFor(0.3);
  kP = 1.1;
  forwardTarget = -9;
  move = task(moveForward);
  waitFor(0.6);
  move.stop();
  stopDrive();
  double driveStartTime = Brain.Timer.value();
  while (((Brain.Timer.value() - driveStartTime < 0.3))) {
    setDriveSpeed(-5.0, -5.0);
  }
  stopDrive();
  waitFor(0.1);
  MogoClamp.set(true);
  waitFor(0.2);
  Intake.spin(forward, 12.0, voltageUnits : : volt);
  waitFor(0.3);
  kP = 0.9;
  forwardTarget = 27;
  move = task(moveForward);
  waitFor(0.2);
  Intake.stop();
  MogoClamp.set(false);
  waitFor(0.7);
  move.stop();
  stopDrive();
  TkP = 11;
  targetTurnAngle = angleToPoint(37, 15) + M_PI;
  move = task(turnToTarget);
  waitFor(0.5);
  move.stop();
  stopDrive();
  kP = 0.91;
  forwardTarget = -distanceToPoint(32, 17);
  move = task(moveForward);
  waitFor(0.7);
  move.stop();
  stopDrive();
  driveStartTime = Brain.Timer.value();
  while (((Brain.Timer.value() - driveStartTime < 0.33))) {
    setDriveSpeed(-5.0, -5.0);
  }
  stopDrive();
  waitFor(0.1);
  MogoClamp.set(true);
  // Intake.spin(forward, 12.0, voltageUnits::volt);
  /*
  TkP = 10;
  targetTurnAngle = angleToPoint(40, 29);
  move = task(turnToTarget);
  waitFor(0.9);
  move.stop();
  stopDrive();
  kP = 0.90;
  forwardTarget = distanceToPoint(32, 24);
  move = task(moveForward);
  waitFor(0.9);
  move.stop();
  stopDrive();
  waitFor(0.4);
  DoinkerMech.set(true);
  waitFor(0.1);
  forwardTarget = -distanceToPoint(30, 12);
  move = task(moveForward);
  waitFor(0.7);
  move.stop();
  stopDrive();
  targetTurnAngle = toRadians(-163);
  move = task(turnToTarget);
  waitFor(0.9);
  move.stop();
  stopDrive();
  DoinkerMech.set(false);
  */
  TkP = 18.0;
  targetTurnAngle = angleToPoint(15, 22);
  move = task(turnToTarget);
  waitFor(0.5);
  move.stop();
  stopDrive();
  kP = 1.2;
  forwardTarget = distanceToPoint(17, 15);
  move = task(moveForward);
  Intake.spin(forward, 12.0, voltageUnits : : volt);
  waitFor(0.7);
  move.stop();
  stopDrive();
  TkP = 14;
  targetTurnAngle = angleToPoint(-3, -16);
  move = task(turnToTarget);
  waitFor(0.5);
  move.stop();
  stopDrive();
  kP = 1.2;
  forwardTarget = distanceToPoint(-5, -20);
  move = task(moveForward);
  waitFor(0.7);
  move.stop();
  stopDrive();
  waitFor(0.5);
  forwardTarget = -16;
  move = task(moveForward);
  waitFor(0.8);
  move.stop();
  stopDrive();
  DoinkerMech.set(true);
  forwardTarget = 11;
  move = task(moveForward);
  waitFor(0.7);
  Intake.stop();
  move.stop();
  stopDrive();
  TkP = 13;
  targetTurnAngle = toRadians(5);
  move = task(turnToTarget);
  waitFor(0.7);
  move.stop();
  stopDrive();
  DoinkerMech.set(false);
  forwardTarget = 25;
  move = task(moveForward);
  waitFor(0.6);
  MogoClamp.set(false);
  waitFor(0.3);
  move.stop();
  stopDrive();
  TkP = 10;
  targetTurnAngle = angleToPoint(39, -12) + M_PI;
  move = task(turnToTarget);
  waitFor(0.5);
  move.stop();
  stopDrive();
  kP = 1.2;
  forwardTarget = -distanceToPoint(39, -3);
  move = task(moveForward);
  waitFor(0.7);
  move.stop();
  stopDrive();
  waitFor(0.5);
  waitFor(2.0);
  // ladybrown.spinToPosition(50, degrees, 200, rpm);
  /*
  forwardTarget = 37.0;
  move = task(moveForward);
  waitFor(0.4);
  Intake.spin(forward, 12.0, voltageUnits: :volt);
  waitFor(0.2);
  Intake.spin(forward, 12.0, voltageUnits: :volt);
  waitFor(0.2);
  Stealer.set(true);
  waitFor(0.1);
  move.stop();
  stopDrive();
  kP = 0.77;
  forwardTarget = -16;
  move = task(moveForward);
  waitFor(0.1);
  Intake.stop();
  Intake.setStopping(hold);
  waitFor(0.3);
  Stealer.set(false);
  waitFor(0.3);
  move.stop();
  stopDrive();
  waitFor(0.15);
  TkP = 11;
  targetTurnAngle = toRadians(-162);
  move = task(turnToTarget);
  waitFor(0.8);
  move.stop();
  stopDrive();
  double driveStartTime = Brain.Timer.value();
  while (((Brain.Timer.value() - driveStartTime < 0.47))) {
  setDriveSpeed(-5.0, -5.0);
  }
  stopDrive();
  waitFor(0.2);
  MogoClamp.set(true);
  waitFor(0.4);
  Intake.setStopping(coast);
  Intake.spin(forward, 12.0, voltageUnits: :volt);
  waitFor(1.0);
  MogoClamp.set(false);
  kP = 1.2;
  forwardTarget = 7;
  move = task(moveForward);
  waitFor(0.3);
  move.stop();
  stopDrive();
  targetTurnAngle = toRadians(-55);
  move = task(turnToTarget);
  waitFor(0.5);
  move.stop();
  stopDrive();
  kP = 1.0;
  forwardTarget = -13;
  move = task(moveForward);
  waitFor(0.6);
  move.stop();
  stopDrive();
  driveStartTime = Brain.Timer.value();
  while (((Brain.Timer.value() - driveStartTime < 0.2))) {
  setDriveSpeed(-6.0, -6.0);
  }
  stopDrive();
  waitFor(0.1);
  MogoClamp.set(true);
  waitFor(0.5);
  Intake.spin(forward, 12.0, voltageUnits: :volt);
  TkP = 11.5;
  targetTurnAngle = toRadians(-130);
  move = task(turnToTarget);
  waitFor(0.5);
  move.stop();
  stopDrive();
  kP = 0.91;
  forwardTarget = 20;
  move = task(moveForward);
  waitFor(0.7);
  move.stop();
  stopDrive();
  while (toDegrees(currentHeading()) < -85){
  setDriveSpeed(3.75, 6.5);
  }
  stopDrive();
  driveStartTime = Brain.Timer.value();
  while (((Brain.Timer.value() - driveStartTime < 0.3))) {
  setDriveSpeed(10.0, 10.0);
  }
  stopDrive();
  setDriveSpeed(0 ,0);
  waitFor(0.8);
  kP = 1.1;
  forwardTarget = -10;
  move = task(moveForward);
  waitFor(0.2);
  DoinkerMech.set(true);
  waitFor(0.2);
  move.stop();
  stopDrive();
  waitFor(0.5);
  MogoClamp.set(false);
  forwardTarget = 12;
  move = task(moveForward);
  waitFor(0.6);
  move.stop();
  stopDrive();
  TkP = 13;
  targetTurnAngle = toRadians(25);
  move = task(turnToTarget);
  waitFor(0.5);
  move.stop();
  stopDrive();
  DoinkerMech.set(false);
  Intake.spin(reverse, 12.0, voltageUnits: :volt);
  waitFor(0.3);
  forwardTarget = 30;
  move = task(moveForward);
  waitFor(0.9);
  move.stop();
  stopDrive();
  TkP = 12.3;
  targetTurnAngle = toRadians(-145);
  move = task(turnToTarget);
  waitFor(0.75);
  move.stop();
  stopDrive();
  forwardTarget = -12;
  move = task(moveForward);
  waitFor(0.9);
  move.stop();
  stopDrive();
  */
  /*
  forwardTarget = -45;
  move = task(moveForward);
  waitFor(1.3);
  Stealer.set(false);
  move.stop();
  stopDrive();
  waitFor(1.0);
  while (toDegrees(currentHeading()) < 20.0) {
  setDriveSpeed(3.0, 5.5);
  }
  stopDrive();
  waitFor(1);
  kP = 1.1;
  forwardTarget = -8;
  move = task(moveForward);
  waitFor(0.4);
  Stealer.set(false);
  move.stop();
  stopDrive();
  waitFor(0.2);
  ladybrown.spinToPosition(650, degrees, 200, rpm);
  wait(0.5, seconds);
  forwardTarget = 5;
  move = task(moveForward);
  waitFor(0.3);
  Stealer.set(false);
  move.stop();
  stopDrive();
  while (toDegrees(currentHeading()) > -65.0) {
  setDriveSpeed(6.0, 1.1);
  }
  stopDrive();
  waitFor(1);
  kP = 1.2;
  forwardTarget = 8;
  move = task(moveForward);
  waitFor(0.3);
  Stealer.set(false);
  move.stop();
  stopDrive();
  */
  /*
  while (toDegrees(currentHeading()) < 25.0) {
  setDriveSpeed(3.0, 5.5);
  }
  stopDrive();
  waitFor(1);
  ladybrown.spinToPosition(610, degrees, 200, rpm);
  wait(0.5, seconds);
  kP = 1.1;
  forwardTarget = -9;
  move = task(moveForward);
  waitFor(1.0);
  move.stop();
  stopDrive();
  waitFor(0.2);
  ladybrown.spinToPosition(700, degrees, 200, rpm);
  ladybrown.stop();
  waitFor(0.3);
  forwardTarget = 7;
  move = task(moveForward);
  waitFor(0.6);
  move.stop();
  stopDrive();
  while (toDegrees(currentHeading()) > -65.0) {
  setDriveSpeed(6.0, 1.0);
  }
  stopDrive();
  waitFor(1);
  */
  // sort.stop();
  Intake.stop();
  waitFor(2);
  Intake.stop();
