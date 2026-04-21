package frc.robot;

import edu.wpi.first.math.util.Units;

public class Constants {

    public static class Shooter {
        public static final int LEFT_ID = 14;
        public static final int RIGHT_ID = 15;

        // 100% shooter command maps to this velocity target.
        public static final double MAX_TARGET_RPS = 100.0;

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

    public static class Drive {
        // These ratio values are common starter assumptions, not proven for your hardware.
        // Verify them against your exact module before final tuning.
        public static final double TRACK_WIDTH_METERS = Units.inchesToMeters(22.5);
        public static final double WHEEL_BASE_METERS = Units.inchesToMeters(22.5);
        public static final double WHEEL_DIAMETER_METERS = Units.inchesToMeters(4.0);
        public static final double DRIVE_GEAR_RATIO = 6.75;
        public static final double TURN_GEAR_RATIO = 12.8;

        public static final int DRIVE_CURRENT_LIMIT = 40;
        public static final int TURN_CURRENT_LIMIT = 20;

        public static final double MAX_SPEED_METERS_PER_SECOND = 4.0;
        public static final double MAX_ANGULAR_SPEED_RADIANS_PER_SECOND = Math.PI * 2.0;
        public static final double TRANSLATION_SLEW_RATE = 6.0;
        public static final double ROTATION_SLEW_RATE = 8.0;
        public static final double MIN_COMMAND_SPEED_METERS_PER_SECOND = 0.05;
        public static final double MIN_COMMAND_OMEGA_RADIANS_PER_SECOND = 0.05;
        public static final double MIN_MODULE_SPEED_METERS_PER_SECOND = 0.02;

        public static final double TURN_kP = 0.7;
        public static final double TURN_kI = 0.0;
        public static final double TURN_kD = 0.0;

        public static final ModuleConfig FRONT_LEFT = new ModuleConfig(1, 2, 10, false, false, 3.40237);
        public static final ModuleConfig FRONT_RIGHT = new ModuleConfig(5, 6, 11, false, false, 1.899068);
        public static final ModuleConfig BACK_LEFT = new ModuleConfig(3, 4, 9, false, false, 0.0);
        public static final ModuleConfig BACK_RIGHT = new ModuleConfig(7, 8, 12, false, false, 0.501612);

        public static class ModuleConfig {
            public final int driveMotorId;
            public final int turnMotorId;
            public final int absoluteEncoderId;
            public final boolean driveInverted;
            public final boolean turnInverted;
            public final double absoluteEncoderOffsetRadians;

            public ModuleConfig(
                int driveMotorId,
                int turnMotorId,
                int absoluteEncoderId,
                boolean driveInverted,
                boolean turnInverted,
                double absoluteEncoderOffsetRadians) {
                this.driveMotorId = driveMotorId;
                this.turnMotorId = turnMotorId;
                this.absoluteEncoderId = absoluteEncoderId;
                this.driveInverted = driveInverted;
                this.turnInverted = turnInverted;
                this.absoluteEncoderOffsetRadians = absoluteEncoderOffsetRadians;
            }
        }
    }

    public static class OI {
        public static final double DEADBAND = 0.08;
        public static final double IDLE_DEADBAND = 0.12;
    }
}
