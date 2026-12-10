// ============================================================================
// FRESHMAN GUIDE: RobotContainer.java
// ----------------------------------------------------------------------------
// This is the "wiring diagram" of the code. It:
//   1. Creates the subsystems and the controller.
//   2. Says what the drivetrain does when nothing else is using it (driving!).
//   3. Says what to do in autonomous (right now: nothing).
//
// On this version (main) only the Drivetrain is created. Intake.java exists
// but is not created here, so the intake does not run yet. If you add buttons
// for mechanisms later, THIS is the file to do it in.
//
// One Xbox controller is used: controller (USB port 0) = DRIVER.
// ============================================================================

package frc.robot;

import edu.wpi.first.math.MathUtil;                      // math helpers (deadband)
import edu.wpi.first.wpilibj.XboxController;              // an Xbox controller
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;         // a command that repeats every 20 ms
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.subsystems.Drivetrain;

public class RobotContainer {

    // Drive settings. MAX_OUTPUT 0.75 = the robot drives at most 75% power.
    // DEADBAND 0.08 = ignore stick movements smaller than 8% (stops drifting).
    private static final double MAX_OUTPUT = 0.75;
    private static final double DEADBAND = 0.08;

    // Create each subsystem ONE time. "new Drivetrain()" runs Drivetrain's constructor.
    private final Drivetrain drivetrain = new Drivetrain();
    // Driver's controller on USB port 0.
    private final XboxController controller = new XboxController(0);

    // Constructor: runs once at robot startup and sets everything up.
    public RobotContainer() {
        configureDefaultCommands();
    }

    // ---- DRIVING (set up by the vice president, do not change) -----------
    // A "default command" runs on a subsystem whenever no other command is using it.
    // For the drivetrain, that means: read the driver's joysticks and drive, all the time.
    // This style is called ARCADE DRIVE: one stick goes forward/back, the other turns.
    private void configureDefaultCommands() {

        drivetrain.setDefaultCommand(
            // RunCommand runs the code inside { } every 20 ms.
            new RunCommand(() -> {

                // LEFT STICK: Forward and backward
                // getLeftY() gives -1.0 to 1.0. (On Xbox controllers, pushing UP gives a NEGATIVE number.)
                double forward = controller.getLeftY();

                // RIGHT STICK: Turn left and right
                double turn = -controller.getRightX();

                // Apply joystick deadbands
                // If the stick is barely touched (less than DEADBAND), treat it as 0.
                forward = MathUtil.applyDeadband(
                    forward, DEADBAND
                );

                turn = MathUtil.applyDeadband(
                    turn, DEADBAND
                );

                // Arcade drive mixing for tank drivetrain
                // To turn, one side goes faster and the other slower.
                // Example: forward = 0.5, turn = 0.2 -> left = 0.7, right = 0.3 (curves one way).
                double leftSpeed = forward + turn;
                double rightSpeed = forward - turn;

                // Normalize outputs to avoid exceeding 1.0
                // Motors can't go above 1.0. If one side is, say, 1.4, divide BOTH sides
                // by 1.4 so the biggest is 1.0 and the turn still feels the same.
                double maxMagnitude = Math.max(
                    1.0,
                    Math.max(
                        Math.abs(leftSpeed),
                        Math.abs(rightSpeed)
                    )
                );

                leftSpeed /= maxMagnitude;   // "/=" means "divide and save back"
                rightSpeed /= maxMagnitude;

                // Apply maximum output limit
                // Scale down to MAX_OUTPUT (75%) so the robot isn't too fast to control.
                double leftOutput = leftSpeed * MAX_OUTPUT;
                double rightOutput = rightSpeed * MAX_OUTPUT;

                // SmartDashboard diagnostics
                // Show the numbers on the laptop so we can check the sticks work.
                SmartDashboard.putNumber(
                    "Forward Input", forward
                );

                SmartDashboard.putNumber(
                    "Turn Input", turn
                );

                SmartDashboard.putNumber(
                    "Left Motor Output", leftOutput
                );

                SmartDashboard.putNumber(
                    "Right Motor Output", rightOutput
                );

                // Send outputs to drivetrain
                drivetrain.drive(leftOutput, rightOutput);

            }, drivetrain)   // "drivetrain" here means this command USES the drivetrain.
        );
    }

    // Robot.java calls this when autonomous starts.
    // Commands.none() = a command that does nothing, so the robot sits still in autonomous.
    // To add an autonomous routine, return a different command here.
    public Command getAutonomousCommand() {
        return Commands.none();
    }
}
