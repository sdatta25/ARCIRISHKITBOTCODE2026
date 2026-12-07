
package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Drivetrain extends SubsystemBase {

    // LEFT MOTORS - WORKING
    private final SparkMax leftMotor =
        new SparkMax(1, MotorType.kBrushed);

    private final SparkMax leftMotor2 =
        new SparkMax(2, MotorType.kBrushed);

    // RIGHT MOTORS - WORKING
    private final SparkMax rightMotor =
        new SparkMax(3, MotorType.kBrushed);

    private final SparkMax rightMotor2 =
        new SparkMax(4, MotorType.kBrushed);

    public Drivetrain() {
        SmartDashboard.putString(
            "Drivetrain Version",
            "MINIMAL TEST"
        );
    }

    public void drive(double leftSpeed, double rightSpeed) {

        leftMotor.set(leftSpeed);
        leftMotor2.set(leftSpeed);

        rightMotor.set(-rightSpeed);
        rightMotor2.set(-rightSpeed);

        SmartDashboard.putNumber(
            "Left Requested", leftSpeed
        );

        SmartDashboard.putNumber(
            "Right Requested", rightSpeed
        );
    }

    public void stop() {
        drive(0, 0);
    }
}
