// Ring rush elimination autonomous, red side (Mar 2025).
// Transcribed from the team's VEX Programming Notebook (High Stakes, 2025). The original
// project files were lost, so this is an excerpt as printed there: project scaffolding
// (motor/sensor definitions, helper functions) and some closing braces are not included.

driveLeftFront.setStopping(coast);
driveLeftBottom.setStopping(coast);
driveLeftTop.setStopping(coast);
driveRightFront.setStopping(coast);
driveRightBottom.setStopping(coast);
driveRightTop.setStopping(coast);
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
  Gyro.setRotation(-12, degrees);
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
  forwardTarget = distanceToPoint(39, 13);
  move = task(moveForward);
  waitFor(0.5);
  Stealer.set(true);
  Intake.spin(forward, 12.0, voltageUnits::volt);
  waitFor(0.4);
  move.stop();
  stopDrive();
  TkP = 16.2;
  targetTurnAngle = angleToPoint(28, 2) + M_PI;
  move = task(turnToTarget);
  waitFor(0.3);
  Intake.stop();
  waitFor(0.2);
  move.stop();
  stopDrive();
  forwardTarget = -distanceToPoint(28, 2);
  move = task(moveForward);
  waitFor(0.7);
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
  while ((toDegrees(currentHeading()) < 65)) {
    setDriveSpeed(-5.0, 0.0);
  }
  move.stop();
  stopDrive();
  Stealer.set(false);
  TkP = 16.5;
  targetTurnAngle = angleToPoint(26, 23);
  move = task(turnToTarget);
  waitFor(0.3);
  move.stop();
  stopDrive();
  kP = 0.95;
  forwardTarget = distanceToPoint(23, 23);
  move = task(moveForward);
  waitFor(1.1);
  move.stop();
  stopDrive();
  TkP = 14.5;
  targetTurnAngle = angleToPoint(-14, 40);
  move = task(turnToTarget);
  waitFor(0.7);
  move.stop();
  stopDrive();
  kP = 1.0;
  forwardTarget = distanceToPoint(-14, 40);
  move = task(moveForward);
  waitFor(0.9);
  move.stop();
  stopDrive();
  waitFor(0.3);
  forwardTarget = -distanceToPoint(-2, 25);
  move = task(moveForward);
  waitFor(0.8);
  move.stop();
  stopDrive();
  TkP = 10.5;
  targetTurnAngle = angleToPoint(-5, -12);
  move = task(turnToTarget);
  waitFor(0.9);
  move.stop();
  stopDrive();
  kP = 1.0;
  forwardTarget = distanceToPoint(0, -12);
  move = task(moveForward);
  waitFor(0.9);
  move.stop();
  stopDrive();
  waitFor(0.3);
  Lift.set(true);
  TkP = 16.5;
  targetTurnAngle = angleToPoint(1, -33);
  move = task(turnToTarget);
  waitFor(0.3);
  move.stop();
  stopDrive();
  forwardTarget = distanceToPoint(1, -33);
  move = task(moveForward);
  waitFor(0.3);
  ladybrown.spinToPosition(85, degrees, 200, rpm);
  waitFor(0.4);
  move.stop();
  stopDrive();
  TkP = 12.5;
  targetTurnAngle = toRadians(i80);
  move = task(turnToTarget);
  waitFor(0.9);
  move.stop();
  stopDrive();
  kP = 0.7;
  forwardTarget = 19;
  move = task(moveForward);
  waitFor(0.4);
  Lift.set(false);
  Intake.stop();
  waitFor(0.4);
  move.stop();
  stopDrive();
  driveStartTime = Brain.Timer.value();
  while (((Brain.Timer.value() - driveStartTime < 0.3))) {
    setDriveSpeed(2.5, 2.5);
  }
  stopDrive();
  kP = 1.2;
  forwardTarget = -7;
  move = task(moveForward);
  ladybrown.spinToPosition(660, degrees, 200, rpm);
  waitFor(0.4);
  move.stop();
  stopDrive();
  forwardTarget = -11;
  move = task(moveForward);
  waitFor(0.3);
  ladybrown.spin(reverse, 12.0, voltageUnits::volt);
  waitFor(0.3);
  move.stop();
  stopDrive();
  waitUntil(LimitSwitch.pressing());
