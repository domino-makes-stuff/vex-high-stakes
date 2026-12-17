// PID controllers for driving straight (moveForward) and turning (turnToTarget).
// Transcribed from the team's VEX Programming Notebook (High Stakes, 2025). The original
// project files were lost, so this is an excerpt as printed there: project scaffolding
// (motor/sensor definitions, helper functions) and some closing braces are not included.

int moveForward() {
  const double initVerticalDrivePosition = verticalDrivePosition(); // current drive position at start of task
  double forwardDerivative;
  double forwardIntegral;
  // double forwardTarget;
  double prevForwardError;
  double forwardPower;
  double forwardThreshold = 0.1; //(forwardTarget - (verticalDrivePosition()-initVerticalDrivePosition))/20;
  // Forward PID constants
  // const double kP = 1.1;//1.1
  const double kI = 0.0; // not working rn
  const double kD = 3.6; // 3.6
  // forwardTarget = distanceToPoint(targetX, targetY);//new sauce
  while (fabs(forwardTarget - (verticalDrivePosition() - initVerticalDrivePosition)) > forwardThreshold) { // FIXME: something's wrong
    forwardError = forwardTarget - (verticalDrivePosition() - initVerticalDrivePosition);
    forwardIntegral = forwardIntegral + forwardError;
    if (forwardError < 5) {
      forwardIntegral = 0;
    }
    if (forwardError > 1000) {
      forwardIntegral = 0;
    }
    forwardDerivative = forwardError - prevForwardError;
    prevForwardError = forwardError;
    forwardPower = forwardError * kP + forwardIntegral * kI + forwardDerivative * kD;
    setDriveSpeed(forwardPower, forwardPower);
    task::sleep(20);
  }
  return 0;
}
int turnToTarget() {
  double turnError;
  double turnDerivative;
  double prevTurnError;
  double turnPower;
  double turnThreshold = findMinAngleDiff(targetTurnAngle, currentHeading()) / 135;
  double TkD = 39.0; // 18.0 40.0
  // double TkP = 13.0;//13.0 for 90 degrees 16.0 for 30 degrees
  // double targetTurnAngle = angleToPoint(targetX, targetY);
  while (fabs(findMinAngleDiff(targetTurnAngle, currentHeading())) > turnThreshold) {
    turnError = findMinAngleDiff(targetTurnAngle, currentHeading()); // FIXME: CHECK THE ORDER OF THE INPUTS
    turnDerivative = turnError - prevTurnError;
    prevTurnError = turnError;
    turnPower = turnError * TkP + turnDerivative * TkD;
    setDriveSpeed(turnPower, -turnPower);
    task::sleep(20);
  }
  return 0;
}
