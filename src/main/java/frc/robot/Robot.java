// ============================================================================
// FRESHMAN GUIDE: Robot.java
// ----------------------------------------------------------------------------
// This file controls WHAT HAPPENS IN EACH MODE of a match.
//
// An FRC match has these modes (picked by the Driver Station laptop):
//   - Disabled:   robot is on but nothing is allowed to move.
//   - Autonomous: the first 15-20 seconds; the robot drives itself, no controllers.
//   - Teleop:     the rest of the match; drivers use Xbox controllers.
//
// WPILib calls the methods below automatically at the right time:
//   - robotInit()      runs ONCE when the robot turns on.
//   - robotPeriodic()  runs every 20 milliseconds (50 times a second), in EVERY mode.
//   - autonomousInit() runs ONCE when autonomous starts.
//   - teleopInit()     runs ONCE when teleop starts.
//   - disabledInit()   runs ONCE when the robot becomes disabled.
//
// We use "command-based" programming. That means:
//   - SUBSYSTEMS are the robot's parts (for example the Drivetrain).
//   - COMMANDS are actions those parts do (drive, shoot, intake).
//   - The COMMAND SCHEDULER is the "manager" that runs the commands.
// All the real setup (which buttons do what) lives in RobotContainer.java.
// ============================================================================

package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

// "extends TimedRobot" means our Robot gets all of TimedRobot's features,
// including being run automatically every 20 ms.
public class Robot extends TimedRobot {

    // RobotContainer holds all our subsystems and controller setup.
    private RobotContainer robotContainer;

    // The command that will run during autonomous (RobotContainer decides which one).
    private Command autonomousCommand;

    // Runs once when the robot powers on.
    @Override
    public void robotInit() {
        // Creating RobotContainer creates every subsystem and sets up the controllers.
        robotContainer = new RobotContainer();
    }

    // Runs every 20 ms in every mode.
    @Override
    public void robotPeriodic() {
        // This line is what actually makes commands run. It checks buttons,
        // starts/stops commands, and calls every subsystem's periodic() method.
        // If you delete this line, NOTHING on the robot will work.
        CommandScheduler.getInstance().run();
    }

    // Runs once when autonomous starts.
    @Override
    public void autonomousInit() {
        // Ask RobotContainer which autonomous routine to run.
        autonomousCommand = robotContainer.getAutonomousCommand();

        // "!= null" means "if we actually got a command back".
        if (autonomousCommand != null) {
            // Start the autonomous command.
            autonomousCommand.schedule();
        }
    }

    // Runs once when teleop (driver control) starts.
    @Override
    public void teleopInit() {
        // If autonomous is still running, stop it so the drivers have control.
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
    }

    // Runs once when the robot is disabled.
    @Override
    public void disabledInit() {
        // WPILib disables motor outputs while the robot is disabled.
    }
}