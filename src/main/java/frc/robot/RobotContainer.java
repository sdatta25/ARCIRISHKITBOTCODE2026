// ============================================================================
// FRESHMAN GUIDE: RobotContainer.java
// ----------------------------------------------------------------------------
// This is the "wiring diagram" of the code. It:
//   1. Creates every subsystem (Drivetrain, Intake, Outtake) and controller.
//   2. Connects controller BUTTONS to robot ACTIONS (button bindings).
//   3. Says what the drivetrain does when nothing else is using it (driving!).
//   4. Sets up the autonomous routines.
//
// If you want to change which button does what, THIS is the file to edit.
//
// Two Xbox controllers are used:
//   - controller (USB port 0) = DRIVER: only drives the robot.
//   - operator   (USB port 1) = OPERATOR: runs the intake and outtake.
// ============================================================================

package frc.robot;

import edu.wpi.first.math.MathUtil;                      // math helpers (deadband)
import edu.wpi.first.wpilibj.GenericHID.RumbleType;       // which side of the controller rumbles
import edu.wpi.first.wpilibj.XboxController;              // an Xbox controller
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser; // a dropdown menu on the dashboard
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;         // a command that repeats every 20 ms
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.button.JoystickButton; // a normal button (A, B, X...)
import edu.wpi.first.wpilibj2.command.button.POVButton;      // the D-pad (arrow pad)
import edu.wpi.first.wpilibj2.command.button.Trigger;        // "do something when X becomes true"

import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Outtake;

public class RobotContainer {

    // Drive settings. MAX_OUTPUT 0.75 = the robot drives at most 75% power.
    // DEADBAND 0.08 = ignore stick movements smaller than 8% (stops drifting).
    private static final double MAX_OUTPUT = 0.75;
    private static final double DEADBAND = 0.08;

    // Create each subsystem ONE time. "new Drivetrain()" runs Drivetrain's constructor.
    private final Drivetrain drivetrain = new Drivetrain();
    private final Outtake outtake = new Outtake();
    private final Intake intake = new Intake();
    // Driver's controller on USB port 0.
    private final XboxController controller = new XboxController(0);
    // Operator's controller on USB port 1.
    private final XboxController operator =
        new XboxController(Constants.Operator.OPERATOR_CONTROLLER_USB_PORT);

    // The "Auto Mode" dropdown on the dashboard, used to pick an autonomous routine.
    private final SendableChooser<Command> autoChooser = new SendableChooser<>();

    // Constructor: runs once at robot startup and sets everything up.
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
    // HOW TO READ A BUTTON BINDING:
    //   new JoystickButton(operator, XboxController.Button.kA.value)  -> "the A button on the operator controller"
    //   .whileTrue(...)  -> run the command WHILE the button is held, stop when let go
    //   .onTrue(...)     -> run the command ONCE when the button is pressed
    //   Commands.startEnd(START, END) -> do START when it begins, do END when it stops
    //   intake::runRoller -> shorthand for "call intake.runRoller()"
    //   POVButton(operator, 0) -> D-pad UP. The number is an angle: 0 = up, 90 = right,
    //                             180 = down, 270 = left.
    private void configureButtonBindings() {
        // D-pad UP (hold): shoot.
        new POVButton(operator, 0)
            .whileTrue(outtake.shootCommand());

        // D-pad DOWN (hold): run the outtake backwards to un-jam it.
        new POVButton(operator, 180)
            .whileTrue(Commands.startEnd(outtake::reverseOuttake, outtake::stop, outtake));

        // A (hold): spin the intake roller to grab a game piece.
        new JoystickButton(operator, XboxController.Button.kA.value)
            .whileTrue(Commands.startEnd(intake::runRoller, intake::stopRoller));

        // B (hold): spin the roller backwards to spit a game piece out.
        new JoystickButton(operator, XboxController.Button.kB.value)
            .whileTrue(Commands.startEnd(intake::reverseRoller, intake::stopRoller));

        // Left bumper (hold): raise the intake.
        new JoystickButton(operator, XboxController.Button.kLeftBumper.value)
            .whileTrue(Commands.startEnd(intake::raiseLifter, intake::stopLifter));

        // Right bumper (hold): lower the intake.
        new JoystickButton(operator, XboxController.Button.kRightBumper.value)
            .whileTrue(Commands.startEnd(intake::lowerLifter, intake::stopLifter));

        // X (press once): automatically lower the intake for a set time.
        new JoystickButton(operator, XboxController.Button.kX.value)
            .onTrue(Commands.runOnce(intake::startDeploy));

        // Back (press once): tell the code "the intake is fully up right now".
        // ignoringDisable(true) = this works even while the robot is disabled.
        new JoystickButton(operator, XboxController.Button.kBack.value)
            .onTrue(Commands.runOnce(intake::zeroLifter).ignoringDisable(true));
    }

    /** Buzzes the operator controller when the intake finishes deploying and when a shot starts feeding. */
    // A Trigger watches a true/false value. onTrue = the moment it changes from false to true.
    private void configureRumble() {
        new Trigger(intake::isDeployed).onTrue(rumbleOperator());
        new Trigger(outtake::isFeeding).onTrue(rumbleOperator());
    }

    // Makes a command that turns rumble on, waits RUMBLE_SECONDS, then turns it off.
    // "() -> ..." is a lambda: a tiny piece of code passed in to run later.
    private Command rumbleOperator() {
        return Commands.startEnd(
                () -> operator.setRumble(RumbleType.kBothRumble, Constants.Operator.RUMBLE_STRENGTH),
                () -> operator.setRumble(RumbleType.kBothRumble, 0.0))
            .withTimeout(Constants.Operator.RUMBLE_SECONDS);
    }

    /** Autonomous options, picked from the "Auto Mode" dropdown on SmartDashboard/Shuffleboard. */
    // Before a match, pick one of these on the laptop. The "default" one is used
    // if nobody picks anything.
    private void configureAutoChooser() {
        autoChooser.setDefaultOption("Drive then shoot", driveThenShootAuto());
        autoChooser.addOption("Drive only", driveAuto());
        autoChooser.addOption("Shoot only", shootAuto());
        autoChooser.addOption("Do nothing", Commands.none());
        SmartDashboard.putData("Auto Mode", autoChooser);
    }

    /** Drives straight for Auto.DRIVE_SECONDS, then stops. */
    // Commands.run(...) = keep driving every 20 ms.
    // .withTimeout(...) = stop after this many seconds.
    // .finallyDo(stop)  = then make sure the wheels stop.
    private Command driveAuto() {
        return Commands.run(
                () -> drivetrain.drive(Constants.Auto.DRIVE_SPEED, Constants.Auto.DRIVE_SPEED),
                drivetrain)
            .withTimeout(Constants.Auto.DRIVE_SECONDS)
            .finallyDo(drivetrain::stop);
    }

    /** Spins up and shoots the preloaded game piece. */
    // Uses the same shoot command as the D-pad, but stops by itself after a set time
    // (because nobody is holding a button in autonomous).
    private Command shootAuto() {
        return outtake.shootCommand()
            .withTimeout(Constants.Outtake.SPIN_UP_SECONDS + Constants.Auto.SHOOT_SECONDS);
    }

    // Drive first, THEN shoot (sequence = one after the other).
    private Command driveThenShootAuto() {
        return Commands.sequence(driveAuto(), shootAuto());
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

    // Robot.java calls this when autonomous starts. It returns whatever was
    // picked in the "Auto Mode" dropdown.
    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}
