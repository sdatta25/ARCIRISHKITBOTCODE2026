package frc.robot.subsystems;

import java.util.Set;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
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

    private static final String TOP_SPEED_KEY = "Outtake/Top Speed";
    private static final String BOTTOM_SPEED_KEY = "Outtake/Bottom Speed";
    private static final String SPIN_UP_KEY = "Outtake/Spin Up Seconds";

    private final SparkMax bottomMotor =
            new SparkMax(Constants.Outtake.BOTTOM_MOTOR_CAN_ID, MotorType.kBrushless);

    private final SparkMax topMotor1 =
            new SparkMax(Constants.Outtake.TOP_MOTOR_1_CAN_ID, MotorType.kBrushless);

    private final SparkMax topMotor2 =
            new SparkMax(Constants.Outtake.TOP_MOTOR_2_CAN_ID, MotorType.kBrushless);

    private boolean feeding = false;

    public Outtake() {
        configureMotor(bottomMotor, Constants.Outtake.BOTTOM_MOTOR_INVERTED);
        configureMotor(topMotor1, Constants.Outtake.TOP_MOTORS_INVERTED);
        configureMotor(topMotor2, Constants.Outtake.TOP_MOTORS_INVERTED);

        SmartDashboard.putNumber(TOP_SPEED_KEY, Constants.Outtake.TOP_MOTORS_SPEED);
        SmartDashboard.putNumber(BOTTOM_SPEED_KEY, Constants.Outtake.BOTTOM_MOTOR_SPEED);
        SmartDashboard.putNumber(SPIN_UP_KEY, Constants.Outtake.SPIN_UP_SECONDS);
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
    public void spinUpTop() {
        topMotor1.set(topSpeed());
        topMotor2.set(topSpeed());
    }

    /** Runs the outtake: bottom motor clockwise, top motors counter-clockwise. */
    public void runOuttake() {
        spinUpTop();
        bottomMotor.set(bottomSpeed());
        feeding = true;
    }

    /** Runs every motor the opposite way to clear a stuck game piece. */
    public void reverseOuttake() {
        bottomMotor.set(-bottomSpeed());
        topMotor1.set(-topSpeed());
        topMotor2.set(-topSpeed());
        feeding = false;
    }

    public void stop() {
        bottomMotor.stopMotor();
        topMotor1.stopMotor();
        topMotor2.stopMotor();
        feeding = false;
    }

    /** True while the bottom motor is feeding a game piece into the top motors. */
    public boolean isFeeding() {
        return feeding;
    }

    /**
     * Shoots: spins up the top motors first, waits the spin-up time, then starts the
     * bottom feed motor. Keeps running until interrupted (button released or timeout),
     * then stops every motor.
     */
    public Command shootCommand() {
        return Commands.sequence(
                runOnce(this::spinUpTop),
                Commands.defer(() -> Commands.waitSeconds(spinUpSeconds()), Set.of()),
                runOnce(this::runOuttake),
                Commands.idle(this))
            .finallyDo(this::stop);
    }

    public Command runOuttakeCommand() {
        return runOnce(this::runOuttake);
    }

    public Command stopCommand() {
        return runOnce(this::stop);
    }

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
