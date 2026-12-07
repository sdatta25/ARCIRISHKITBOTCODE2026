package frc.robot;

/** Central location for robot-wide configuration. */
public final class Constants {
    private Constants() {}

    public static final class Operator {
        public static final int DRIVER_CONTROLLER_USB_PORT = 0;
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
        private Intake() {}
    }
}
