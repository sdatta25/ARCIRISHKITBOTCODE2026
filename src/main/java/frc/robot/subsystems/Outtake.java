// ============================================================================
// FRESHMAN GUIDE: Outtake.java
// ----------------------------------------------------------------------------
// The outtake shoots game pieces OUT of the robot. It has three NEO motors:
//   - 1 BOTTOM motor (at the back): the "feeder". It pushes the game piece up
//     into the top wheels.
//   - 2 TOP motors: the "shooter". They spin fast and fling the game piece out.
//
// To shoot well, the top wheels must be at full speed BEFORE the game piece
// touches them. So shooting happens in steps:
//   1. Start the top motors.  2. Wait a moment.  3. Start the bottom feeder.
//
// Like the Intake, this file only says HOW the outtake moves. The buttons
// that make it move are in RobotContainer.java.
// ============================================================================

package frc.robot.subsystems;

// Set is a Java list-like container. Used once below (in shootCommand).
import java.util.Set;

// ---- REV (motor controller) imports ----
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

// ---- WPILib imports ----
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;   // an action the robot does
import edu.wpi.first.wpilibj2.command.Commands;  // a toolbox for building commands
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

/**
 * Outtake subsystem with three NEO motors (from the IRISH bot CAD, "new outtake fixed"):
 * - Bottom motor (bottom, at the back of the outtake): spins CLOCKWISE and feeds the game piece.
 * - Top motor 1 and top motor 2 (stacked at the top): spin COUNTER-CLOCKWISE and shoot.
 *
 * REV motors spin counter-clockwise for a positive command when not inverted, so the
 * bottom motor is inverted and the two top motors are not. Every motor is then given a
 * positive speed, and each one turns the direction listed above.
 *
 * Speeds and spin-up time can be changed live from SmartDashboard ("Outtake/..." keys)
 * without redeploying. They reset to the Constants values when the robot reboots.
 */
public class Outtake extends SubsystemBase {

    // These are the names of the boxes on the dashboard where you can type in new speeds.
    private static final String TOP_SPEED_KEY = "Outtake/Top Speed";
    private static final String BOTTOM_SPEED_KEY = "Outtake/Bottom Speed";
    private static final String SPIN_UP_KEY = "Outtake/Spin Up Seconds";

    // Create the three motor controllers using the CAN IDs from Constants.java.
    private final SparkMax bottomMotor =
            new SparkMax(Constants.Outtake.BOTTOM_MOTOR_CAN_ID, MotorType.kBrushless);

    private final SparkMax topMotor1 =
            new SparkMax(Constants.Outtake.TOP_MOTOR_1_CAN_ID, MotorType.kBrushless);

    private final SparkMax topMotor2 =
            new SparkMax(Constants.Outtake.TOP_MOTOR_2_CAN_ID, MotorType.kBrushless);

    // true while the bottom motor is pushing a game piece into the shooter.
    private boolean feeding = false;

    // Constructor: runs once when the robot starts.
    public Outtake() {
        // Give each motor its settings. Only the "inverted" setting is different.
        configureMotor(bottomMotor, Constants.Outtake.BOTTOM_MOTOR_INVERTED);
        configureMotor(topMotor1, Constants.Outtake.TOP_MOTORS_INVERTED);
        configureMotor(topMotor2, Constants.Outtake.TOP_MOTORS_INVERTED);

        // Put the starting speeds on the dashboard. You can then edit them there live.
        SmartDashboard.putNumber(TOP_SPEED_KEY, Constants.Outtake.TOP_MOTORS_SPEED);
        SmartDashboard.putNumber(BOTTOM_SPEED_KEY, Constants.Outtake.BOTTOM_MOTOR_SPEED);
        SmartDashboard.putNumber(SPIN_UP_KEY, Constants.Outtake.SPIN_UP_SECONDS);
    }

    // One method that sets up any of the three motors, so we don't repeat code 3 times.
    private void configureMotor(SparkMax motor, boolean inverted) {
        SparkMaxConfig config = new SparkMaxConfig();

        // COAST = wheels spin down freely when stopped (better for shooter wheels).
        config.idleMode(IdleMode.kCoast)
              .inverted(inverted)
              .smartCurrentLimit(Constants.Outtake.CURRENT_LIMIT);

        motor.configure(
                config,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
    }

    // These three read the CURRENT value from the dashboard. If the dashboard
    // has nothing, they use the default from Constants.java instead.
    private double topSpeed() {
        return SmartDashboard.getNumber(TOP_SPEED_KEY, Constants.Outtake.TOP_MOTORS_SPEED);
    }

    private double bottomSpeed() {
        return SmartDashboard.getNumber(BOTTOM_SPEED_KEY, Constants.Outtake.BOTTOM_MOTOR_SPEED);
    }

    private double spinUpSeconds() {
        return SmartDashboard.getNumber(SPIN_UP_KEY, Constants.Outtake.SPIN_UP_SECONDS);
    }

    /** Spins only the two top (shooter) motors, counter-clockwise. */
    // Step 1 of shooting.
    public void spinUpTop() {
        topMotor1.set(topSpeed());
        topMotor2.set(topSpeed());
    }

    /** Runs the outtake: bottom motor clockwise, top motors counter-clockwise. */
    // Step 3 of shooting: everything on, game piece goes out.
    public void runOuttake() {
        spinUpTop();
        bottomMotor.set(bottomSpeed());
        feeding = true;
    }

    /** Runs every motor the opposite way to clear a stuck game piece. */
    // The "-" signs flip every motor's direction.
    public void reverseOuttake() {
        bottomMotor.set(-bottomSpeed());
        topMotor1.set(-topSpeed());
        topMotor2.set(-topSpeed());
        feeding = false;
    }

    // Turns all three motors off.
    public void stop() {
        bottomMotor.stopMotor();
        topMotor1.stopMotor();
        topMotor2.stopMotor();
        feeding = false;
    }

    /** True while the bottom motor is feeding a game piece into the top motors. */
    // Used in RobotContainer to rumble the controller when a shot happens.
    public boolean isFeeding() {
        return feeding;
    }

    /**
     * Shoots: spins up the top motors first, waits the spin-up time, then starts the
     * bottom feed motor. Keeps running until interrupted (button released or timeout),
     * then stops every motor.
     */
    // A "Command" is a step-by-step action. Commands.sequence(...) runs steps in order:
    //   1. runOnce(spinUpTop)       -> start the top motors
    //   2. waitSeconds(...)         -> wait for them to reach speed
    //                                  ("defer" means read the wait time from the
    //                                  dashboard right when the shot starts)
    //   3. runOnce(runOuttake)      -> start the bottom feeder too
    //   4. idle(this)               -> keep everything running until the button is let go
    // .finallyDo(stop) -> no matter how it ends, turn every motor off.
    // "this::spinUpTop" is Java shorthand for "call this object's spinUpTop() method".
    public Command shootCommand() {
        return Commands.sequence(
                runOnce(this::spinUpTop),
                Commands.defer(() -> Commands.waitSeconds(spinUpSeconds()), Set.of()),
                runOnce(this::runOuttake),
                Commands.idle(this))
            .finallyDo(this::stop);
    }

    // A command that turns the outtake on once (and leaves it on).
    public Command runOuttakeCommand() {
        return runOnce(this::runOuttake);
    }

    // A command that turns the outtake off once.
    public Command stopCommand() {
        return runOnce(this::stop);
    }

    // Runs automatically every 20 ms. Sends live motor info to the dashboard.
    // Current (A) = amps used. Temp (C) = heat. RPM = how fast it's spinning.
    // If both top RPMs are not close to each other, one wheel may be slipping or broken.
    @Override
    public void periodic() {
        SmartDashboard.putBoolean("Outtake/Feeding", feeding);

        SmartDashboard.putNumber("Outtake/Bottom Current (A)", bottomMotor.getOutputCurrent());
        SmartDashboard.putNumber("Outtake/Top 1 Current (A)", topMotor1.getOutputCurrent());
        SmartDashboard.putNumber("Outtake/Top 2 Current (A)", topMotor2.getOutputCurrent());

        SmartDashboard.putNumber("Outtake/Bottom Temp (C)", bottomMotor.getMotorTemperature());
        SmartDashboard.putNumber("Outtake/Top 1 Temp (C)", topMotor1.getMotorTemperature());
        SmartDashboard.putNumber("Outtake/Top 2 Temp (C)", topMotor2.getMotorTemperature());

        SmartDashboard.putNumber("Outtake/Bottom RPM", bottomMotor.getEncoder().getVelocity());
        SmartDashboard.putNumber("Outtake/Top 1 RPM", topMotor1.getEncoder().getVelocity());
        SmartDashboard.putNumber("Outtake/Top 2 RPM", topMotor2.getEncoder().getVelocity());
    }
}
