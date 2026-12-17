// Tracking-wheel odometry task (vertical + horizontal wheels and gyro heading).
// Transcribed from the team's VEX Programming Notebook (High Stakes, 2025). The original
// project files were lost, so this is an excerpt as printed there: project scaffolding
// (motor/sensor definitions, helper functions) and some closing braces are not included.

int odometry() {
  // variable initialization
  const double VERTICALWHEEL_OFFSET = -4.25;  // vertical tracker wheel distance from center -4.25
  const double HORIZONTALWHEEL_OFFSET = -5.5; // horizontal tracker wheel distance from center -5.5
  double prevVertical;                        // previous value of vertical tracking wheel
  double prevHorizontal;                      // previous value of horizontal tracking wheel
  double prevAngle;                           // previus angle
  double dVertical;                           // change in vertical distance
  double dHorizontal;                         // change in horizontal distance
  double dAngle;                              // change in angular orientation
  double arcAngle2;                           // isoceles trangle in arc, change the name later
  double verticalArcRadius;
  double horizontalArcRadius;
  double verticalLinearDist;
  double horizontalLinearDist;
  double dVerticalXx;
  double dVerticalY;
  double dHorizontalX;
  double dHorizontalY;
  double dLocalX;
  double dLocalY;
  double dGlobalX;
  double dGlobalY;
  // Initial Values
  prevVertical = verticalDrivePosition();
  prevHorizontal = horizontalDrivePosition();
  prevAngle = currentHeading();
  while (true) {
    // change in value
    // finding change in the tracking wheel
    dVertical = verticalDrivePosition() - prevVertical;
    dHorizontal = horizontalDrivePosition() - prevHorizontal;
    dAngle = currentHeading() - prevAngle;
    // if there is nonzero change in angular orientation
    if (dAngle != 0) {
      // Find the seconds arc angle based on the change in orientation
      arcAngle2 = M_PI / 2.0 - dAngle / 2.0; // is there even a seconds angle??
      // find change in XY of the Vertical are of motion
      //  calculate the vertical arc radius
      verticalArcRadius = dVertical / dAngle + VERTICALWHEEL_OFFSET; // plus offset or minus??
      // find the linear vertical distance
      verticalLinearDist = verticalArcRadius * dAngle; // going off my own calculations
      // find change in X and Y of the vertical arc
      dVerticalX = (verticalLinearDist / dAngle) * (1 - cos(dAngle));
      dVerticalY = (verticalLinearDist / dAngle) * sin(dAngle);
