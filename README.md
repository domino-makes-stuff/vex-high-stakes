# VEX High Stakes autonomous code (Team 8800T)

Autonomous programs and control code for the Team 8800T Desert Titans robot in VRC High Stakes (2024-25), written in C++ with VEXcode. I carried over coding techniques from my previous lead programmer while independently testing and developing the odometry equations and code from scratch. Throughout this process, I documented all my work in the team's programming notebook.

The robot won the Arizona state championship (Skills and Teamwork awards) and reached division eliminations and won the Judges Award at the VEX World Championship.

## Important note

The original project files were lost with the team's old laptops. These files were **transcribed from the code screenshots in the team's programming notebook** and cleaned up by hand. They are excerpts: the project scaffolding (motor and sensor definitions, helper functions such as `setDriveSpeed` and `distanceToPoint`) and some closing braces are not included, so they will not build on their own. Treat them as a record of the algorithms and routes, not a ready-to-flash project.

## What is here

| File | What it is |
| --- | --- |
| `pid.cpp` | `moveForward()` and `turnToTarget()`: PID loops (P, I and D terms) that drive straight and turn to a heading |
| `odometry.cpp` | Odometry task that tracks the robot's X/Y position from a vertical and a horizontal tracking wheel plus the gyro heading (excerpt) |
| `auton_awp.cpp` | Autonomous Win Point routine (right side, February 2025 version) |
| `auton_solo_awp.cpp` | Solo AWP written for the state tournament rules: score the alliance stake and rings on the goals, then touch the ladder, with no help from a partner |
| `auton_goal_rush.cpp` | Elimination autonomous that scores a ring on the center goal, lets go of it, grabs the goal near the ladder, and takes the bottom corner ring |
| `auton_ring_rush.cpp` | Elimination autonomous that takes center rings with the doinker arms, scores on a goal, and finishes at the alliance stake |
| `auton_skills.cpp` | One-minute programming skills run: fill two goals, grab a third, score the wall stakes, then hang on the ladder |

Goal rush, ring rush and AWP were written for one side of the field and mirrored for the other sides.

## How the control code works

- **Move to point:** the robot computes the distance and angle to a target point from its odometry, then drives with a forward PID and turns with a separate turn PID.
- **Tuning:** kP depends on how far or how much the robot is going. Constants from the code comments:
  - Forward kP: 0.91 above 15 in, 1.1 for 10-15 in, 1.2 for 5 in, 1.5 for 2.5 in.
  - Turn TkP without a goal: 12.5 at 180 degrees, 12.7 at 150, 12.4 at 120, 13.0 at 90, 14.5 at 60, 16 at 30.
  - Turn TkP with a goal clamped: 10.25 at 180 degrees, 10.8 at 150, 11.2 at 120, 11.5 at 90, 12.7 at 60, 14.3 at 30.
- **Position fix-up:** target coordinates were measured by pushing the robot to each point on the field and recording what the odometry read, so small odometry errors cancel out.

## Toolchain

VEXcode (C++). The team tried PROS with LemLib and the JAR template early in the season, but went back to VEXcode after template and download problems.
