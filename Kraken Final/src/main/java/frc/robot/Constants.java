package frc.robot;

public class Constants {

    public static class Shooter {
        public static final int LEFT_ID = 14;
        public static final int RIGHT_ID = 15;

        public static final double kP = 0.12;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double kV = 0.12;

        public static final double TOLERANCE_RPS = 2.0;

        public static final double MAX_VOLTAGE = 12.0;
        public static final int CURRENT_LIMIT = 40;

        public static final double RAMP_RATE = 0.25;
    }

    public static class Intake {
        public static final int MOTOR_ID = 18;
        public static final double SPEED = 1.0;
    }
}