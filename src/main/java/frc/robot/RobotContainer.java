
package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.subsystems.Drivetrain;

public class RobotContainer {

    private static final double MAX_OUTPUT = 0.75;
    private static final double DEADBAND = 0.08;

    private final Drivetrain drivetrain = new Drivetrain();
    private final XboxController controller = new XboxController(0);

    public RobotContainer() {
        configureDefaultCommands();
    }

    private void configureDefaultCommands() {

        drivetrain.setDefaultCommand(
            new RunCommand(() -> {

                // LEFT STICK: Forward and backward
                double forward = controller.getLeftY();

                // RIGHT STICK: Turn left and right
                double turn = -controller.getRightX();

                // Apply joystick deadbands
                forward = MathUtil.applyDeadband(
                    forward, DEADBAND
                );

                turn = MathUtil.applyDeadband(
                    turn, DEADBAND
                );

                // Arcade drive mixing for tank drivetrain
                double leftSpeed = forward + turn;
                double rightSpeed = forward - turn;

                // Normalize outputs to avoid exceeding 1.0
                double maxMagnitude = Math.max(
                    1.0,
                    Math.max(
                        Math.abs(leftSpeed),
                        Math.abs(rightSpeed)
                    )
                );

                leftSpeed /= maxMagnitude;
                rightSpeed /= maxMagnitude;

                // Apply maximum output limit
                double leftOutput = leftSpeed * MAX_OUTPUT;
                double rightOutput = rightSpeed * MAX_OUTPUT;

                // SmartDashboard diagnostics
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

            }, drivetrain)
        );
    }

    public Command getAutonomousCommand() {
        return Commands.none();
    }
}
