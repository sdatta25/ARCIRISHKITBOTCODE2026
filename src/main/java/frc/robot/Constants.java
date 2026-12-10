package frc.robot;

/** Central location for robot-wide configuration. */
public final class Constants {
    private Constants() {}

    public static final class Operator {
        public static final int DRIVER_CONTROLLER_USB_PORT = 0;
        public static final int OPERATOR_CONTROLLER_USB_PORT = 1;

        /** Rumble strength (0 to 1) and length when the intake deploys or a shot starts. */
        public static final double RUMBLE_STRENGTH = 1.0;
        public static final double RUMBLE_SECONDS = 0.3;
        private Operator() {}
    }

    public static final class Drive {
        /** Example CAN IDs only; verify against the actual robot before testing. */
        public static final int LEFT_MOTOR_CAN_ID = 1;
        public static final int RIGHT_MOTOR_CAN_ID = 3;
        public static final int LEFT_MOTOR2_CAN_ID = 2;
        public static final int RIGHT_MOTOR2_CAN_ID = 4;
        public static final double MAX_OUTPUT = 0.35;
        public static final double JOYSTICK_DEADBAND = 0.08;
        public static final boolean RIGHT_MOTOR_INVERTED = true;
        private Drive() {}
    }

    public static final class Intake {
        /** Made-up CAN IDs (drivetrain uses 1-4); verify against the actual robot before testing. */
        public static final int LIFTER_MOTOR_CAN_ID = 5;
        public static final int ROLLER_MOTOR_CAN_ID = 6;

        /** Lifter motor runs positive (not inverted); roller motor runs negative (inverted). */
        public static final boolean LIFTER_INVERTED = false;
        public static final boolean ROLLER_INVERTED = true;

        public static final int LIFTER_CURRENT_LIMIT = 40;
        public static final int ROLLER_CURRENT_LIMIT = 30;

        /** Lifter: positive lowers the intake, negative raises it. */
        public static final double LIFTER_DOWN_SPEED = 0.25;
        public static final double LIFTER_UP_SPEED = -0.45;
        public static final double DEPLOY_TIME_SECONDS = 0.5;

        /** Roller: positive command pulls game pieces in (motor itself is inverted). */
        public static final double ROLLER_INTAKE_SPEED = 1.0;

        /**
         * Lifter soft limits, in motor rotations. The encoder is set to 0 when the robot
         * turns on, so the intake MUST start fully raised. Made-up numbers: measure the real
         * "fully down" position on the dashboard ("Intake/Lifter Position") and put it here.
         */
        public static final double LIFTER_UP_LIMIT_ROTATIONS = 0.0;
        public static final double LIFTER_DOWN_LIMIT_ROTATIONS = 10.0;
        private Intake() {}
    }

    public static final class Outtake {
        /** Made-up CAN IDs (drivetrain 1-4, intake 5-6); verify against the actual robot before testing. */
        public static final int BOTTOM_MOTOR_CAN_ID = 7;
        public static final int TOP_MOTOR_1_CAN_ID = 8;
        public static final int TOP_MOTOR_2_CAN_ID = 9;

        /** Bottom motor spins clockwise (inverted); top motors spin counter-clockwise (not inverted). */
        public static final boolean BOTTOM_MOTOR_INVERTED = true;
        public static final boolean TOP_MOTORS_INVERTED = false;

        public static final int CURRENT_LIMIT = 40;

        /** Duty-cycle speeds (0 to 1), based on the Albany outtake. */
        public static final double BOTTOM_MOTOR_SPEED = 0.357142857143;
        public static final double TOP_MOTORS_SPEED = 1.0;

        /** How long the top motors spin up before the bottom feed motor starts. */
        public static final double SPIN_UP_SECONDS = 0.5;
        private Outtake() {}
    }

    public static final class Auto {
        /**
         * Drive speed in autonomous (no MAX_OUTPUT scaling). Negative is the same direction the
         * robot goes when the driver pushes the left stick forward. Flip the sign if it drives
         * the wrong way.
         */
        public static final double DRIVE_SPEED = -0.3;
        public static final double DRIVE_SECONDS = 2.0;

        /** How long the outtake feeds after spinning up. */
        public static final double SHOOT_SECONDS = 2.0;
        private Auto() {}
    }
}
