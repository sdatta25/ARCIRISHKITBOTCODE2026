package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj2.command.Command;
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

    private final SparkMax bottomMotor =
            new SparkMax(Constants.Outtake.BOTTOM_MOTOR_CAN_ID, MotorType.kBrushless);

    private final SparkMax topMotor1 =
            new SparkMax(Constants.Outtake.TOP_MOTOR_1_CAN_ID, MotorType.kBrushless);

    private final SparkMax topMotor2 =
            new SparkMax(Constants.Outtake.TOP_MOTOR_2_CAN_ID, MotorType.kBrushless);

    public Outtake() {
        configureMotor(bottomMotor, Constants.Outtake.BOTTOM_MOTOR_INVERTED);
        configureMotor(topMotor1, Constants.Outtake.TOP_MOTORS_INVERTED);
        configureMotor(topMotor2, Constants.Outtake.TOP_MOTORS_INVERTED);
    }

    private void configureMotor(SparkMax motor, boolean inverted) {
        SparkMaxConfig config = new SparkMaxConfig();

        config.idleMode(IdleMode.kCoast)
              .inverted(inverted)
              .smartCurrentLimit(Constants.Outtake.CURRENT_LIMIT);

        motor.configure(
                config,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
    }

    /** Runs the outtake: bottom motor clockwise, top motors counter-clockwise. */
    public void runOuttake() {
        bottomMotor.set(Constants.Outtake.BOTTOM_MOTOR_SPEED);
        topMotor1.set(Constants.Outtake.TOP_MOTORS_SPEED);
        topMotor2.set(Constants.Outtake.TOP_MOTORS_SPEED);
    }

    /** Runs every motor the opposite way to clear a stuck game piece. */
    public void reverseOuttake() {
        bottomMotor.set(-Constants.Outtake.BOTTOM_MOTOR_SPEED);
        topMotor1.set(-Constants.Outtake.TOP_MOTORS_SPEED);
        topMotor2.set(-Constants.Outtake.TOP_MOTORS_SPEED);
    }

    public void stop() {
        bottomMotor.stopMotor();
        topMotor1.stopMotor();
        topMotor2.stopMotor();
    }

    public Command runOuttakeCommand() {
        return runOnce(this::runOuttake);
    }

    public Command stopCommand() {
        return runOnce(this::stop);
    }
}
