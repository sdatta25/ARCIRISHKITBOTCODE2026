// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

// ============================================================================
// FRESHMAN GUIDE: Main.java
// ----------------------------------------------------------------------------
// This is the very first file that runs when the robot turns on. Every Java
// program starts in a method called "main", and this is ours.
//
// All it does is tell WPILib (the FRC code library) "start the robot using
// the Robot class". After that, Robot.java takes over.
//
// You almost NEVER need to edit this file. Leave it alone.
// ============================================================================

// "package" says which folder this file lives in (src/main/java/frc/robot).
package frc.robot;

// "import" lets us use code someone else wrote. RobotBase is from WPILib.
import edu.wpi.first.wpilibj.RobotBase;

/**
 * Do NOT add any static variables to this class, or any initialization at all. Unless you know what
 * you are doing, do not modify this file except to change the parameter class to the startRobot
 * call.
 */
public final class Main {
  // A "private constructor" means nobody can create a Main object. We only need main() below.
  private Main() {}

  /**
   * Main initialization function. Do not perform any initialization here.
   *
   * <p>If you change your main robot class, change the parameter type.
   */
  public static void main(String... args) {
    // "Robot::new" means "make a new Robot object". WPILib then runs it forever
    // until the robot is turned off.
    RobotBase.startRobot(Robot::new);
  }
}
