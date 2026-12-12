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
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;


public class Outtake extends SubsystemBase {

    // These are the names of the boxes on the dashboard where you can type in new speeds.
    private static final String TOP_SPEED_KEY = "Outtake/Top Speed";
    private static final String BOTTOM_SPEED_KEY = "Outtake/Bottom Speed";
    private static final String SPIN_UP_KEY = "Outtake/Spin Up Seconds";

    // Create the three motor controllers using the CAN IDs from Constants.java.
    private final SparkMax bottomMotor =
            new SparkMax(Constants.Outtake.BOTTOM_MOTOR_CAN_ID, MotorType.kBrushless);

    private final TalonFX topMotor1 =
            new TalonFX(Constants.Outtake.TOP_MOTOR_1_CAN_ID);

    private final SparkMax topMotor2 =
            new SparkMax(Constants.Outtake.TOP_MOTOR_2_CAN_ID, MotorType.kBrushless);

    // true while the bottom motor is pushing a game piece into the shooter.
    private boolean feeding = false;

    // Constructor: runs once when the robot starts.
    public Outtake() {
        // Give each motor its settings. Only the "inverted" setting is different.
        configureMotor(bottomMotor, Constants.Outtake.BOTTOM_MOTOR_INVERTED);
        configureKrakenMotor(topMotor1, Constants.Outtake.TOP_MOTORS_INVERTED);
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

    private void configureKrakenMotor(TalonFX motor, boolean inverted) {
        TalonFXConfiguration config = new TalonFXConfiguration();

        MotorOutputConfigs outputConfig = config.MotorOutput;
        outputConfig.NeutralMode = NeutralModeValue.Coast;
        outputConfig.Inverted = inverted
                ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive;

        CurrentLimitsConfigs currentConfig = config.CurrentLimits;
        currentConfig.SupplyCurrentLimit = Constants.Outtake.CURRENT_LIMIT;
        currentConfig.SupplyCurrentLimitEnable = true;

        motor.getConfigurator().apply(config);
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

    
    public boolean isFeeding() {
        return feeding;
    }

    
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
        SmartDashboard.putNumber("Outtake/Top 1 Current (A)", topMotor1.getSupplyCurrent().getValueAsDouble());
        SmartDashboard.putNumber("Outtake/Top 2 Current (A)", topMotor2.getOutputCurrent());

        SmartDashboard.putNumber("Outtake/Bottom Temp (C)", bottomMotor.getMotorTemperature());
        SmartDashboard.putNumber("Outtake/Top 1 Temp (C)", topMotor1.getDeviceTemp().getValueAsDouble());
        SmartDashboard.putNumber("Outtake/Top 2 Temp (C)", topMotor2.getMotorTemperature());

        SmartDashboard.putNumber("Outtake/Bottom RPM", bottomMotor.getEncoder().getVelocity());
        SmartDashboard.putNumber("Outtake/Top 1 RPM", topMotor1.getVelocity().getValueAsDouble() * 60.0);
        SmartDashboard.putNumber("Outtake/Top 2 RPM", topMotor2.getEncoder().getVelocity());
    }

}