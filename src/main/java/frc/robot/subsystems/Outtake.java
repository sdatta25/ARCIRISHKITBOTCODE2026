// ============================================================================
// FRESHMAN GUIDE: Outtake.java
// ----------------------------------------------------------------------------
// The outtake shoots game pieces OUT of the robot. It has three NEO motors:
//   - 1 BOTTOM motor (at the back): the "feeder". It pushes the game piece up
//     into the top wheels.
//   - 2 TOP motors: the "shooter". They spin fast and fling the game piece out.
//
// Like the Intake, this file only says HOW the outtake moves. The buttons
// that make it move are in RobotContainer.java.
// ============================================================================

package frc.robot.subsystems;

// ---- REV (motor controller) imports ----
import com.revrobotics.PersistMode;           // whether settings survive a power-off
import com.revrobotics.ResetMode;             // whether to wipe old settings first
import com.revrobotics.spark.SparkLowLevel.MotorType; // brushed or brushless
import com.revrobotics.spark.SparkMax;        // the SPARK MAX motor controller
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode; // brake or coast
import com.revrobotics.spark.config.SparkMaxConfig;          // a bundle of settings

// ---- WPILib imports ----
import edu.wpi.first.wpilibj2.command.Command;   // an action the robot does
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

/**
 * Outtake subsystem with three NEO motors (from the IRISH bot CAD, "new outtake fixed"):
 * - Bottom motor (bottom, at the back of the outtake): spins CLOCKWISE.
 * - Top motor 1 and top motor 2 (stacked at the top): spin COUNTER-CLOCKWISE.
 *
 * REV motors spin counter-clockwise for a positive command when not inverted, so the
 * bottom motor is inverted and the two top motors are not. Every motor is then given a
 * positive speed, and each one turns the direction listed above.
 */
public class Outtake extends SubsystemBase {

    // Create the three motor controllers using the CAN IDs from Constants.java.
    // "kBrushless" because NEOs are brushless motors.
    private final SparkMax bottomMotor =
            new SparkMax(Constants.Outtake.BOTTOM_MOTOR_CAN_ID, MotorType.kBrushless);

    private final SparkMax topMotor1 =
            new SparkMax(Constants.Outtake.TOP_MOTOR_1_CAN_ID, MotorType.kBrushless);

    private final SparkMax topMotor2 =
            new SparkMax(Constants.Outtake.TOP_MOTOR_2_CAN_ID, MotorType.kBrushless);

    // Constructor: runs once when the robot starts.
    public Outtake() {
        // Give each motor its settings. Only the "inverted" setting is different.
        configureMotor(bottomMotor, Constants.Outtake.BOTTOM_MOTOR_INVERTED);
        configureMotor(topMotor1, Constants.Outtake.TOP_MOTORS_INVERTED);
        configureMotor(topMotor2, Constants.Outtake.TOP_MOTORS_INVERTED);
    }

    // One method that sets up any of the three motors, so we don't repeat code 3 times.
    private void configureMotor(SparkMax motor, boolean inverted) {
        SparkMaxConfig config = new SparkMaxConfig();

        // COAST = wheels spin down freely when stopped (better for shooter wheels).
        // inverted = which way is "positive".
        // smartCurrentLimit = max amps, protects the motor if it gets stuck.
        config.idleMode(IdleMode.kCoast)
              .inverted(inverted)
              .smartCurrentLimit(Constants.Outtake.CURRENT_LIMIT);

        // Send the settings to the motor controller and save them.
        motor.configure(
                config,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
    }

    /** Runs the outtake: bottom motor clockwise, top motors counter-clockwise. */
    // .set(speed) = run the motor at this power (-1.0 to 1.0).
    public void runOuttake() {
        bottomMotor.set(Constants.Outtake.BOTTOM_MOTOR_SPEED);
        topMotor1.set(Constants.Outtake.TOP_MOTORS_SPEED);
        topMotor2.set(Constants.Outtake.TOP_MOTORS_SPEED);
    }

    /** Runs every motor the opposite way to clear a stuck game piece. */
    // The "-" signs flip every motor's direction.
    public void reverseOuttake() {
        bottomMotor.set(-Constants.Outtake.BOTTOM_MOTOR_SPEED);
        topMotor1.set(-Constants.Outtake.TOP_MOTORS_SPEED);
        topMotor2.set(-Constants.Outtake.TOP_MOTORS_SPEED);
    }

    // Turns all three motors off.
    public void stop() {
        bottomMotor.stopMotor();
        topMotor1.stopMotor();
        topMotor2.stopMotor();
    }

    // A "Command" is an action the scheduler can run.
    // runOnce(...) = do this one time. "this::runOuttake" = call runOuttake().
    // (These two aren't used by any button right now, but are ready if needed.)
    public Command runOuttakeCommand() {
        return runOnce(this::runOuttake);
    }

    public Command stopCommand() {
        return runOnce(this::stop);
    }
}
