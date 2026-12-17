// Autonomous Win Point program, right side (first version, Feb 2025).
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
  Gyro.setRotation(0, degrees);
  /*
  driveLeftFront.setStopping(hold);
  driveLeftBottom.setStopping(hold);
  driveLeftTop.setStopping(hold);
  driveRightFront.setStopping(hold);
  driveRightBottom.setStopping(hold);
  driveRightTop.setStopping(hold);
  ladybrown.setStopping(coast);
  */
  Gyro.calibrate();
  wait(2.0, seconds);
  ladybrown.spinToPosition(550, degrees, 200, rpm);
  wait(0.1, seconds);
  kP = 0.91;
  forwardTarget = -15;
  move = task(moveForward);
  waitFor(0.6);
  move.stop();
  stopDrive();
  TkP = 14.0;
  targetTurnAngle = toRadians(-50);
  move = task(turnToTarget);
  ladybrown.spin(reverse, 200, rpm);
  waitUntil(LimitSwitch.pressing());
  ladybrown.stop();
  waitFor(0.4);
  move.stop();
  ladybrown.resetPosition();
  stopDrive();
  Lift.set(true);
  forwardTarget = 22;
  Intake.spin(forward, 12.0, voltageUnits::volt);
  move = task(moveForward);
  waitFor(0.9);
  Lift.set(false);
  move.stop();
  Intake.stop();
  Intake.setStopping(hold);
  stopDrive();
  TkP = 15;
  targetTurnAngle = toRadians(13);
  move = task(turnToTarget);
  waitFor(0.6);
  move.stop();
  stopDrive();
  forwardTarget = -22;
  move = task(moveForward);
  waitFor(1.0);
  move.stop();
  stopDrive();
  double driveStartTime = Brain.Timer.value();
  while (((Brain.Timer.value() - driveStartTime < 0.32))) {
    setDriveSpeed(-6.0, -6.0);
  }
  stopDrive();
  waitFor(0.1);
  MogoClamp.set(true);
  waitFor(0.5);
  Intake.setStopping(coast);
  Intake.spin(forward, 12.0, voltageUnits::volt);
  TkP = 10.5;
  targetTurnAngle = toRadians(130);
  move = task(turnToTarget);
  waitFor(0.7);
  move.stop();
  stopDrive();
  kP = 1.1;
  forwardTarget = 16;
  move = task(moveForward);
  waitFor(1.2);
  move.stop();
  stopDrive();
  TkP = 13.5;
  targetTurnAngle = toRadians(76);
  move = task(turnToTarget);
  waitFor(1.2);
  move.stop();
  stopDrive();
  kP = 0.9;
