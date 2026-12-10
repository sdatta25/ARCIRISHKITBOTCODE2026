
// ============================================================================
// FRESHMAN GUIDE: Drivetrain.java
// ----------------------------------------------------------------------------
// The drivetrain is the wheels and motors that move the robot around.
//
// Our robot uses a TANK DRIVE: there are two motors on the left side and two
// on the right side. To go straight, both sides spin the same way. To turn,
// one side spins faster (or backwards) compared to the other.
//
// A "subsystem" is one part of the robot. Each subsystem is its own class
// that "extends SubsystemBase", so the command scheduler knows about it.
//
// Each motor is plugged into a SPARK MAX motor controller. The roboRIO talks
// to each SPARK MAX over a wire called the CAN bus. Every SPARK MAX has its
// own CAN ID number (like an address), set with the REV Hardware Client app.
// ============================================================================

// This file is in the "subsystems" folder, so its package ends in ".subsystems".
package frc.robot.subsystems;

// SparkMax is the code version of the SPARK MAX motor controller (from REVLib).
import com.revrobotics.spark.SparkMax;
// MotorType tells the SPARK MAX if the motor is brushed or brushless.
import com.revrobotics.spark.SparkLowLevel.MotorType;

// SmartDashboard lets us show numbers on the Driver Station laptop.
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
// SubsystemBase is the WPILib class every subsystem is built on.
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Drivetrain extends SubsystemBase {

    // Each line creates one motor controller: new SparkMax(CAN ID, motor type).
    // "kBrushed" means these are brushed motors (like the CIM motors in the kit).
    // "private final" means only this class can use it, and it never gets replaced.

    // LEFT MOTORS - WORKING
    private final SparkMax leftMotor =
        new SparkMax(1, MotorType.kBrushed);   // front-left motor, CAN ID 1

    private final SparkMax leftMotor2 =
        new SparkMax(2, MotorType.kBrushed);   // back-left motor, CAN ID 2

    // RIGHT MOTORS - WORKING
    private final SparkMax rightMotor =
        new SparkMax(3, MotorType.kBrushed);   // front-right motor, CAN ID 3

    private final SparkMax rightMotor2 =
        new SparkMax(4, MotorType.kBrushed);   // back-right motor, CAN ID 4

    // The constructor runs once, when RobotContainer does "new Drivetrain()".
    public Drivetrain() {
        // Puts a label on the dashboard so we can tell which version of the code is running.
        SmartDashboard.putString(
            "Drivetrain Version",
            "MINIMAL TEST"
        );
    }

    /**
     * Sets the speed of each side of the robot.
     * Speeds go from -1.0 (full backwards) to 1.0 (full forwards). 0 means stopped.
     */
    public void drive(double leftSpeed, double rightSpeed) {

        // Both left motors get the same speed.
        leftMotor.set(leftSpeed);
        leftMotor2.set(leftSpeed);

        // The right motors are mounted facing the opposite way (mirror image),
        // so we flip the sign with "-" to make both sides drive the same direction.
        rightMotor.set(-rightSpeed);
        rightMotor2.set(-rightSpeed);

        // Show the requested speeds on the dashboard for debugging.
        SmartDashboard.putNumber(
            "Left Requested", leftSpeed
        );

        SmartDashboard.putNumber(
            "Right Requested", rightSpeed
        );
    }

    // Stops the robot by setting both sides to 0.
    public void stop() {
        drive(0, 0);
    }
}
