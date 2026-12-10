
package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.POVButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Outtake;

public class RobotContainer {

    private static final double MAX_OUTPUT = 0.75;
    private static final double DEADBAND = 0.08;

    private final Drivetrain drivetrain = new Drivetrain();
    private final Outtake outtake = new Outtake();
    private final Intake intake = new Intake();
    private final XboxController controller = new XboxController(0);
    private final XboxController operator =
        new XboxController(Constants.Operator.OPERATOR_CONTROLLER_USB_PORT);

    private final SendableChooser<Command> autoChooser = new SendableChooser<>();

    public RobotContainer() {
        configureDefaultCommands();
        configureButtonBindings();
        configureRumble();
        configureAutoChooser();
    }

    /**
     * The driver controller (USB 0) only drives, set up the same as main.
     * All mechanisms are on the operator controller (USB 1), laid out like the
     * 6905 Albany swerve code:
     *
     * Outtake:
     * - D-pad up (hold):    shoot (top motors spin up first, then the bottom motor feeds)
     * - D-pad down (hold):  reverse outtake to clear a stuck game piece
     *
     * Intake:
     * - A (hold):            roller in
     * - B (hold):            roller out
     * - Left bumper (hold):  lifter up
     * - Right bumper (hold): lifter down
     * - X (press):           timed deploy (lowers lifter for DEPLOY_TIME_SECONDS)
     * - Back (press):        zero the lifter (only press when the intake is fully raised)
     *
     * Intake commands do not require the subsystem, so the roller and lifter can run at the same time.
     */
    private void configureButtonBindings() {
        new POVButton(operator, 0)
            .whileTrue(outtake.shootCommand());

        new POVButton(operator, 180)
            .whileTrue(Commands.startEnd(outtake::reverseOuttake, outtake::stop, outtake));

        new JoystickButton(operator, XboxController.Button.kA.value)
            .whileTrue(Commands.startEnd(intake::runRoller, intake::stopRoller));

        new JoystickButton(operator, XboxController.Button.kB.value)
            .whileTrue(Commands.startEnd(intake::reverseRoller, intake::stopRoller));

        new JoystickButton(operator, XboxController.Button.kLeftBumper.value)
            .whileTrue(Commands.startEnd(intake::raiseLifter, intake::stopLifter));

        new JoystickButton(operator, XboxController.Button.kRightBumper.value)
            .whileTrue(Commands.startEnd(intake::lowerLifter, intake::stopLifter));

        new JoystickButton(operator, XboxController.Button.kX.value)
            .onTrue(Commands.runOnce(intake::startDeploy));

        new JoystickButton(operator, XboxController.Button.kBack.value)
            .onTrue(Commands.runOnce(intake::zeroLifter).ignoringDisable(true));
    }

    /** Buzzes the operator controller when the intake finishes deploying and when a shot starts feeding. */
    private void configureRumble() {
        new Trigger(intake::isDeployed).onTrue(rumbleOperator());
        new Trigger(outtake::isFeeding).onTrue(rumbleOperator());
    }

    private Command rumbleOperator() {
        return Commands.startEnd(
                () -> operator.setRumble(RumbleType.kBothRumble, Constants.Operator.RUMBLE_STRENGTH),
                () -> operator.setRumble(RumbleType.kBothRumble, 0.0))
            .withTimeout(Constants.Operator.RUMBLE_SECONDS);
    }

    /** Autonomous options, picked from the "Auto Mode" dropdown on SmartDashboard/Shuffleboard. */
    private void configureAutoChooser() {
        autoChooser.setDefaultOption("Drive then shoot", driveThenShootAuto());
        autoChooser.addOption("Drive only", driveAuto());
        autoChooser.addOption("Shoot only", shootAuto());
        autoChooser.addOption("Do nothing", Commands.none());
        SmartDashboard.putData("Auto Mode", autoChooser);
    }

    /** Drives straight for Auto.DRIVE_SECONDS, then stops. */
    private Command driveAuto() {
        return Commands.run(
                () -> drivetrain.drive(Constants.Auto.DRIVE_SPEED, Constants.Auto.DRIVE_SPEED),
                drivetrain)
            .withTimeout(Constants.Auto.DRIVE_SECONDS)
            .finallyDo(drivetrain::stop);
    }

    /** Spins up and shoots the preloaded game piece. */
    private Command shootAuto() {
        return outtake.shootCommand()
            .withTimeout(Constants.Outtake.SPIN_UP_SECONDS + Constants.Auto.SHOOT_SECONDS);
    }

    private Command driveThenShootAuto() {
        return Commands.sequence(driveAuto(), shootAuto());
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
        return autoChooser.getSelected();
    }
}
