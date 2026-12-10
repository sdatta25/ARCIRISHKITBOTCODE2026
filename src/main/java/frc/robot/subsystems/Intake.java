package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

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

    private final SparkMax lifterMotor =
            new SparkMax(Constants.Intake.LIFTER_MOTOR_CAN_ID, MotorType.kBrushless);

    private final SparkMax rollerMotor =
            new SparkMax(Constants.Intake.ROLLER_MOTOR_CAN_ID, MotorType.kBrushless);

    private final Timer deployTimer = new Timer();

    private boolean deploying = false;
    private boolean deployed = false;

    public Intake() {
        configureLifterMotor();
        configureRollerMotor();
        zeroLifter();
    }

    private void configureLifterMotor() {
        SparkMaxConfig config = new SparkMaxConfig();

        config.idleMode(IdleMode.kBrake)
              .inverted(Constants.Intake.LIFTER_INVERTED)
              .smartCurrentLimit(Constants.Intake.LIFTER_CURRENT_LIMIT);

        // Positive (down) stops at the down limit, negative (up) stops at the up limit.
        config.softLimit
              .forwardSoftLimit(Constants.Intake.LIFTER_DOWN_LIMIT_ROTATIONS)
              .forwardSoftLimitEnabled(true)
              .reverseSoftLimit(Constants.Intake.LIFTER_UP_LIMIT_ROTATIONS)
              .reverseSoftLimitEnabled(true);

        lifterMotor.configure(
                config,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
    }

    private void configureRollerMotor() {
        SparkMaxConfig config = new SparkMaxConfig();

        config.idleMode(IdleMode.kCoast)
              .inverted(Constants.Intake.ROLLER_INVERTED)
              .smartCurrentLimit(Constants.Intake.ROLLER_CURRENT_LIMIT);

        rollerMotor.configure(
                config,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
    }

    /** Starts a timed deploy: the lifter runs down until DEPLOY_TIME_SECONDS has passed. */
    public void startDeploy() {
        if (!deployed) {
            deployTimer.reset();
            deployTimer.start();
            deploying = true;
        }
    }

    /** Runs the roller to pull game pieces in. */
    public void runRoller() {
        rollerMotor.set(Constants.Intake.ROLLER_INTAKE_SPEED);
    }

    /** Runs the roller backwards to spit game pieces out. */
    public void reverseRoller() {
        rollerMotor.set(-Constants.Intake.ROLLER_INTAKE_SPEED);
    }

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
        deploying = false;
        deployed = false;
    }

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
    public void zeroLifter() {
        lifterMotor.getEncoder().setPosition(Constants.Intake.LIFTER_UP_LIMIT_ROTATIONS);
    }

    public double getLifterPosition() {
        return lifterMotor.getEncoder().getPosition();
    }

    public boolean isDeployed() {
        return deployed;
    }

    @Override
    public void periodic() {
        if (deploying) {
            if (deployTimer.get() < Constants.Intake.DEPLOY_TIME_SECONDS) {
                lowerLifter();
            } else {
                stopLifter();
                deployTimer.stop();
                deploying = false;
                deployed = true;
            }
        }

        SmartDashboard.putBoolean("Intake/Deployed", deployed);
        SmartDashboard.putNumber("Intake/Lifter Position", getLifterPosition());
        SmartDashboard.putNumber("Intake/Lifter Current (A)", lifterMotor.getOutputCurrent());
        SmartDashboard.putNumber("Intake/Roller Current (A)", rollerMotor.getOutputCurrent());
        SmartDashboard.putNumber("Intake/Lifter Temp (C)", lifterMotor.getMotorTemperature());
        SmartDashboard.putNumber("Intake/Roller Temp (C)", rollerMotor.getMotorTemperature());
        SmartDashboard.putNumber("Intake/Roller RPM", rollerMotor.getEncoder().getVelocity());
    }
}
