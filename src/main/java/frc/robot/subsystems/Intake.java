package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

/**
 * Intake subsystem with two NEO motors:
 * - Lifter: raises/lowers the intake (motor is NOT inverted, i.e. positive).
 * - Roller: spins to pull game pieces in (motor is INVERTED, i.e. negative).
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
    }

    private void configureLifterMotor() {
        SparkMaxConfig config = new SparkMaxConfig();

        config.idleMode(IdleMode.kBrake)
              .inverted(Constants.Intake.LIFTER_INVERTED)
              .smartCurrentLimit(Constants.Intake.LIFTER_CURRENT_LIMIT);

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
    }
}
