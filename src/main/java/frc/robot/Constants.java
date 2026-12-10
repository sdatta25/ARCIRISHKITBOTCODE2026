// ============================================================================
// FRESHMAN GUIDE: Constants.java
// ----------------------------------------------------------------------------
// This file holds all the "settings" numbers for the robot in ONE place:
// CAN IDs, motor speeds, current limits, timings, etc.
//
// Why? If we need to change a speed, we change it here once, instead of
// hunting through every file. Other files use these like:
//     Constants.Intake.ROLLER_INTAKE_SPEED
//
// Word guide:
//   - "public static final" = a value anyone can read, that never changes
//     while the robot runs. (Names in ALL_CAPS are a Java habit for these.)
//   - int     = a whole number (1, 2, 40)
//   - double  = a decimal number (0.25, 1.0)
//   - boolean = true or false
//   - Each "class" inside here (Operator, Drive, Intake...) is just a group
//     to keep related settings together.
//   - "private Xxx() {}" lines stop anyone from making an object of that group.
//     You can ignore them.
// ============================================================================

package frc.robot;

/** Central location for robot-wide configuration. */
public final class Constants {
    private Constants() {}

    // ---- Controllers ------------------------------------------------------
    public static final class Operator {
        // USB port numbers from the Driver Station "USB" tab.
        // Port 0 = driver (drives the robot). Port 1 = operator (runs intake/outtake).
        public static final int DRIVER_CONTROLLER_USB_PORT = 0;
        public static final int OPERATOR_CONTROLLER_USB_PORT = 1;

        /** Rumble strength (0 to 1) and length when the intake deploys or a shot starts. */
        // 1.0 = strongest buzz. 0.3 seconds = a short buzz.
        public static final double RUMBLE_STRENGTH = 1.0;
        public static final double RUMBLE_SECONDS = 0.3;
        private Operator() {}
    }

    // ---- Drivetrain (wheels) ---------------------------------------------
    // HEADS UP: nothing uses these Drive values right now. Drivetrain.java types
    // its CAN IDs (1-4) directly, and RobotContainer.java has its own
    // MAX_OUTPUT (0.75) and DEADBAND (0.08). Changing the numbers below will NOT
    // change how the robot drives. Change them in those files instead.
    public static final class Drive {
        /** Example CAN IDs only; verify against the actual robot before testing. */
        // CAN ID = the "address" of each SPARK MAX motor controller on the robot.
        public static final int LEFT_MOTOR_CAN_ID = 1;
        public static final int RIGHT_MOTOR_CAN_ID = 3;
        public static final int LEFT_MOTOR2_CAN_ID = 2;
        public static final int RIGHT_MOTOR2_CAN_ID = 4;
        // Top speed limit (0.35 = 35% power).
        public static final double MAX_OUTPUT = 0.35;
        // Deadband: ignore tiny joystick movements smaller than this (stops drifting).
        public static final double JOYSTICK_DEADBAND = 0.08;
        // true = flip the right side's direction because it's mounted mirrored.
        public static final boolean RIGHT_MOTOR_INVERTED = true;
        private Drive() {}
    }

    // ---- Intake (picks up game pieces) -----------------------------------
    public static final class Intake {
        /** Made-up CAN IDs (drivetrain uses 1-4); verify against the actual robot before testing. */
        // Lifter = moves the intake up and down. Roller = spins to grab game pieces.
        public static final int LIFTER_MOTOR_CAN_ID = 5;
        public static final int ROLLER_MOTOR_CAN_ID = 6;

        /** Lifter motor runs positive (not inverted); roller motor runs negative (inverted). */
        // "Inverted" = the motor spins the opposite way for the same command.
        public static final boolean LIFTER_INVERTED = false;
        public static final boolean ROLLER_INVERTED = true;

        // Current limit in amps. Stops the motor from pulling too much power and
        // overheating or tripping the breaker when it gets stuck.
        public static final int LIFTER_CURRENT_LIMIT = 40;
        public static final int ROLLER_CURRENT_LIMIT = 30;

        /** Lifter: positive lowers the intake, negative raises it. */
        // Speeds go from -1.0 to 1.0. Raising is faster because it fights gravity.
        public static final double LIFTER_DOWN_SPEED = 0.25;
        public static final double LIFTER_UP_SPEED = -0.45;
        // How long (seconds) the X-button "auto deploy" lowers the intake for.
        public static final double DEPLOY_TIME_SECONDS = 0.5;

        /** Roller: positive command pulls game pieces in (motor itself is inverted). */
        public static final double ROLLER_INTAKE_SPEED = 1.0;

        /**
         * Lifter soft limits, in motor rotations. The encoder is set to 0 when the robot
         * turns on, so the intake MUST start fully raised. Made-up numbers: measure the real
         * "fully down" position on the dashboard ("Intake/Lifter Position") and put it here.
         */
        // A "soft limit" is a stop line in the code: the motor refuses to go past it.
        // The motor's built-in encoder counts how many times it has turned (rotations).
        public static final double LIFTER_UP_LIMIT_ROTATIONS = 0.0;
        public static final double LIFTER_DOWN_LIMIT_ROTATIONS = 10.0;
        private Intake() {}
    }

    // ---- Outtake (shoots game pieces out) --------------------------------
    public static final class Outtake {
        /** Made-up CAN IDs (drivetrain 1-4, intake 5-6); verify against the actual robot before testing. */
        // Bottom motor = feeds the game piece up. Two top motors = shoot it out.
        public static final int BOTTOM_MOTOR_CAN_ID = 7;
        public static final int TOP_MOTOR_1_CAN_ID = 8;
        public static final int TOP_MOTOR_2_CAN_ID = 9;

        /** Bottom motor spins clockwise (inverted); top motors spin counter-clockwise (not inverted). */
        public static final boolean BOTTOM_MOTOR_INVERTED = true;
        public static final boolean TOP_MOTORS_INVERTED = false;

        // Current limit in amps for all three outtake motors.
        public static final int CURRENT_LIMIT = 40;

        /** Duty-cycle speeds (0 to 1), based on the Albany outtake. */
        // "Duty cycle" = percent power. 0.357 = about 36% power, 1.0 = full power.
        public static final double BOTTOM_MOTOR_SPEED = 0.357142857143;
        public static final double TOP_MOTORS_SPEED = 1.0;

        /** How long the top motors spin up before the bottom feed motor starts. */
        // Shooter wheels need a moment to reach full speed, or the shot comes out weak.
        public static final double SPIN_UP_SECONDS = 0.5;
        private Outtake() {}
    }

    // ---- Autonomous (robot drives itself at the start) -------------------
    public static final class Auto {
        /**
         * Drive speed in autonomous (no MAX_OUTPUT scaling). Negative is the same direction the
         * robot goes when the driver pushes the left stick forward. Flip the sign if it drives
         * the wrong way.
         */
        public static final double DRIVE_SPEED = -0.3;
        // How many seconds the robot drives in autonomous.
        public static final double DRIVE_SECONDS = 2.0;

        /** How long the outtake feeds after spinning up. */
        public static final double SHOOT_SECONDS = 2.0;
        private Auto() {}
    }
}
