// ============================================================================
// FRESHMAN GUIDE: Intake.java
// ----------------------------------------------------------------------------
// The intake is the part of the robot that picks game pieces up off the floor.
// It has two NEO motors (NEO = a brushless motor made by REV):
//   1. LIFTER: swings the whole intake DOWN to the floor and back UP.
//   2. ROLLER: spins wheels that grab the game piece and pull it in.
//
// This class only says HOW the intake can move (methods like runRoller()).
// It does NOT decide WHEN. The buttons that call these methods are set up
// in RobotContainer.java.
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
import edu.wpi.first.wpilibj.Timer;           // a stopwatch
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard; // shows numbers on the laptop
import edu.wpi.first.wpilibj2.command.SubsystemBase;        // base for every subsystem
import frc.robot.Constants;                   // our settings file

/**
 * Intake subsystem with two NEO motors:
 * - Lifter: raises/lowers the intake (motor is NOT inverted, i.e. positive).
 * - Roller: spins to pull game pieces in (motor is INVERTED, i.e. negative).
 *
 * The lifter has soft limits so it cannot be driven past fully up or fully down. The
 * lifter encoder is set to 0 at power-on, so the intake must start fully raised. If it
 * did not, raise it by hand/with the button and press the "zero lifter" button.
 */
public class Intake extends SubsystemBase {

    // Create the two motor controllers. The CAN ID numbers come from Constants.java.
    // "kBrushless" because NEOs are brushless motors.
    private final SparkMax lifterMotor =
            new SparkMax(Constants.Intake.LIFTER_MOTOR_CAN_ID, MotorType.kBrushless);

    private final SparkMax rollerMotor =
            new SparkMax(Constants.Intake.ROLLER_MOTOR_CAN_ID, MotorType.kBrushless);

    // A stopwatch used to time the automatic deploy (X button).
    private final Timer deployTimer = new Timer();

    // "deploying" = the intake is lowering right now by itself.
    // "deployed"  = the auto-deploy finished, so the intake should be down.
    private boolean deploying = false;
    private boolean deployed = false;

    // Constructor: runs once when the robot starts (RobotContainer does "new Intake()").
    public Intake() {
        configureLifterMotor();
        configureRollerMotor();
        // Assume the intake starts fully UP, so call that position "0".
        zeroLifter();
    }

    // Sends settings to the lifter's SPARK MAX.
    private void configureLifterMotor() {
        SparkMaxConfig config = new SparkMaxConfig();

        // BRAKE mode = when the motor stops, it holds still (so the intake doesn't flop down).
        // inverted = which way is "positive".
        // smartCurrentLimit = max amps, protects the motor if it gets stuck.
        config.idleMode(IdleMode.kBrake)
              .inverted(Constants.Intake.LIFTER_INVERTED)
              .smartCurrentLimit(Constants.Intake.LIFTER_CURRENT_LIMIT);

        // Positive (down) stops at the down limit, negative (up) stops at the up limit.
        // "forward" = positive direction = DOWN. "reverse" = negative direction = UP.
        // These stop the lifter from crashing into the frame or the floor.
        config.softLimit
              .forwardSoftLimit(Constants.Intake.LIFTER_DOWN_LIMIT_ROTATIONS)
              .forwardSoftLimitEnabled(true)
              .reverseSoftLimit(Constants.Intake.LIFTER_UP_LIMIT_ROTATIONS)
              .reverseSoftLimitEnabled(true);

        // Actually send the settings to the motor controller.
        // kResetSafeParameters = clear old settings first.
        // kPersistParameters = save them so they stay even after power-off.
        lifterMotor.configure(
                config,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
    }

    // Sends settings to the roller's SPARK MAX.
    private void configureRollerMotor() {
        SparkMaxConfig config = new SparkMaxConfig();

        // COAST mode = when the motor stops, the rollers spin down freely (no sudden jerk).
        config.idleMode(IdleMode.kCoast)
              .inverted(Constants.Intake.ROLLER_INVERTED)
              .smartCurrentLimit(Constants.Intake.ROLLER_CURRENT_LIMIT);

        rollerMotor.configure(
                config,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
    }

    /** Starts a timed deploy: the lifter runs down until DEPLOY_TIME_SECONDS has passed. */
    // This only STARTS it. The actual lowering happens in periodic() below.
    public void startDeploy() {
        // "!deployed" means "not already deployed". Don't deploy twice.
        if (!deployed) {
            deployTimer.reset();   // set stopwatch back to 0
            deployTimer.start();   // start counting
            deploying = true;
        }
    }

    /** Runs the roller to pull game pieces in. */
    public void runRoller() {
        rollerMotor.set(Constants.Intake.ROLLER_INTAKE_SPEED);
    }

    /** Runs the roller backwards to spit game pieces out. */
    // The "-" makes the speed negative, so it spins the other way.
    public void reverseRoller() {
        rollerMotor.set(-Constants.Intake.ROLLER_INTAKE_SPEED);
    }

    // Turns the roller off.
    public void stopRoller() {
        rollerMotor.stopMotor();
    }

    /** Lowers the intake (positive direction). */
    public void lowerLifter() {
        lifterMotor.set(Constants.Intake.LIFTER_DOWN_SPEED);
    }

    /** Raises the intake (negative direction). Cancels any timed deploy. */
    public void raiseLifter() {
        lifterMotor.set(Constants.Intake.LIFTER_UP_SPEED);
        // The intake is going up, so it's no longer deploying or deployed.
        deploying = false;
        deployed = false;
    }

    // Turns the lifter off (brake mode makes it hold its position).
    public void stopLifter() {
        lifterMotor.stopMotor();
    }

    /** Stops both motors and cancels any timed deploy. */
    public void stopAll() {
        deploying = false;
        deployTimer.stop();
        stopLifter();
        stopRoller();
    }

    /** Tells the lifter it is fully raised right now (sets its encoder to the up limit). */
    // The encoder is a sensor inside the NEO that counts rotations. This resets the
    // count so "right now" = fully up. Only use it when the intake really is fully up!
    public void zeroLifter() {
        lifterMotor.getEncoder().setPosition(Constants.Intake.LIFTER_UP_LIMIT_ROTATIONS);
    }

    // Returns how many rotations the lifter motor has turned since it was zeroed.
    public double getLifterPosition() {
        return lifterMotor.getEncoder().getPosition();
    }

    // Returns true if the auto-deploy finished. Used to rumble the controller.
    public boolean isDeployed() {
        return deployed;
    }

    // periodic() is called automatically every 20 ms (50 times per second).
    @Override
    public void periodic() {
        // If an auto-deploy is happening...
        if (deploying) {
            // ...and the stopwatch hasn't reached the deploy time yet, keep lowering.
            if (deployTimer.get() < Constants.Intake.DEPLOY_TIME_SECONDS) {
                lowerLifter();
            } else {
                // Time's up: stop the lifter and mark the intake as deployed.
                stopLifter();
                deployTimer.stop();
                deploying = false;
                deployed = true;
            }
        }

        // Send live info to the dashboard so we can watch it on the laptop.
        // "Current (A)" = amps the motor is using. High amps while not moving = stuck!
        // "Temp (C)" = motor temperature in Celsius. Above ~80 C is too hot.
        // "RPM" = rotations per minute (how fast it's spinning).
        SmartDashboard.putBoolean("Intake/Deployed", deployed);
        SmartDashboard.putNumber("Intake/Lifter Position", getLifterPosition());
        SmartDashboard.putNumber("Intake/Lifter Current (A)", lifterMotor.getOutputCurrent());
        SmartDashboard.putNumber("Intake/Roller Current (A)", rollerMotor.getOutputCurrent());
        SmartDashboard.putNumber("Intake/Lifter Temp (C)", lifterMotor.getMotorTemperature());
        SmartDashboard.putNumber("Intake/Roller Temp (C)", rollerMotor.getMotorTemperature());
        SmartDashboard.putNumber("Intake/Roller RPM", rollerMotor.getEncoder().getVelocity());
    }
}
