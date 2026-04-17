package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class DriveSubsystem extends SubsystemBase {

    private final SwerveModule frontLeft = new SwerveModule(Constants.Drive.FRONT_LEFT);
    private final SwerveModule frontRight = new SwerveModule(Constants.Drive.FRONT_RIGHT);
    private final SwerveModule backLeft = new SwerveModule(Constants.Drive.BACK_LEFT);
    private final SwerveModule backRight = new SwerveModule(Constants.Drive.BACK_RIGHT);

    private final SwerveDriveKinematics kinematics =
        new SwerveDriveKinematics(
            new Translation2d(Constants.Drive.WHEEL_BASE_METERS / 2.0, Constants.Drive.TRACK_WIDTH_METERS / 2.0),
            new Translation2d(Constants.Drive.WHEEL_BASE_METERS / 2.0, -Constants.Drive.TRACK_WIDTH_METERS / 2.0),
            new Translation2d(-Constants.Drive.WHEEL_BASE_METERS / 2.0, Constants.Drive.TRACK_WIDTH_METERS / 2.0),
            new Translation2d(-Constants.Drive.WHEEL_BASE_METERS / 2.0, -Constants.Drive.TRACK_WIDTH_METERS / 2.0));
    private double commandedXSpeed;
    private double commandedYSpeed;
    private double commandedOmega;

    public DriveSubsystem() {
        zeroTurningEncoders();
    }

    public void drive(double xSpeedMetersPerSecond, double ySpeedMetersPerSecond, double omegaRadiansPerSecond) {
        commandedXSpeed = xSpeedMetersPerSecond;
        commandedYSpeed = ySpeedMetersPerSecond;
        commandedOmega = omegaRadiansPerSecond;

        ChassisSpeeds chassisSpeeds =
            new ChassisSpeeds(xSpeedMetersPerSecond, ySpeedMetersPerSecond, omegaRadiansPerSecond);

        SwerveModuleState[] states = kinematics.toSwerveModuleStates(chassisSpeeds);
        setModuleStates(states);
    }

    public void zeroTurningEncoders() {
        frontLeft.zeroTurningEncoder();
        frontRight.zeroTurningEncoder();
        backLeft.zeroTurningEncoder();
        backRight.zeroTurningEncoder();
    }

    public void stop() {
        commandedXSpeed = 0;
        commandedYSpeed = 0;
        commandedOmega = 0;

        frontLeft.stop();
        frontRight.stop();
        backLeft.stop();
        backRight.stop();
    }

    @Override
    public void periodic() {
        SmartDashboard.putString("Drive/FrontLeft", frontLeft.getState().toString());
        SmartDashboard.putString("Drive/FrontRight", frontRight.getState().toString());
        SmartDashboard.putString("Drive/BackLeft", backLeft.getState().toString());
        SmartDashboard.putString("Drive/BackRight", backRight.getState().toString());

        SmartDashboard.putNumber("Drive/CommandedXSpeedMps", commandedXSpeed);
        SmartDashboard.putNumber("Drive/CommandedYSpeedMps", commandedYSpeed);
        SmartDashboard.putNumber("Drive/CommandedOmegaRadPerSec", commandedOmega);

        SmartDashboard.putNumber("Drive/FrontLeftAbsoluteDegrees", frontLeft.getAbsoluteAngleDegrees());
        SmartDashboard.putNumber("Drive/FrontRightAbsoluteDegrees", frontRight.getAbsoluteAngleDegrees());
        SmartDashboard.putNumber("Drive/BackLeftAbsoluteDegrees", backLeft.getAbsoluteAngleDegrees());
        SmartDashboard.putNumber("Drive/BackRightAbsoluteDegrees", backRight.getAbsoluteAngleDegrees());

        SmartDashboard.putNumber("Drive/FrontLeftRelativeDegrees", frontLeft.getRelativeTurningAngleDegrees());
        SmartDashboard.putNumber("Drive/FrontRightRelativeDegrees", frontRight.getRelativeTurningAngleDegrees());
        SmartDashboard.putNumber("Drive/BackLeftRelativeDegrees", backLeft.getRelativeTurningAngleDegrees());
        SmartDashboard.putNumber("Drive/BackRightRelativeDegrees", backRight.getRelativeTurningAngleDegrees());

        SmartDashboard.putNumber("Drive/FrontLeftTargetDegrees", frontLeft.getTargetAngleDegrees());
        SmartDashboard.putNumber("Drive/FrontRightTargetDegrees", frontRight.getTargetAngleDegrees());
        SmartDashboard.putNumber("Drive/BackLeftTargetDegrees", backLeft.getTargetAngleDegrees());
        SmartDashboard.putNumber("Drive/BackRightTargetDegrees", backRight.getTargetAngleDegrees());

        SmartDashboard.putNumber("Drive/FrontLeftAngleErrorDegrees", frontLeft.getAngleErrorDegrees());
        SmartDashboard.putNumber("Drive/FrontRightAngleErrorDegrees", frontRight.getAngleErrorDegrees());
        SmartDashboard.putNumber("Drive/BackLeftAngleErrorDegrees", backLeft.getAngleErrorDegrees());
        SmartDashboard.putNumber("Drive/BackRightAngleErrorDegrees", backRight.getAngleErrorDegrees());

        SmartDashboard.putNumber("Drive/FrontLeftSpeedMps", frontLeft.getState().speedMetersPerSecond);
        SmartDashboard.putNumber("Drive/FrontRightSpeedMps", frontRight.getState().speedMetersPerSecond);
        SmartDashboard.putNumber("Drive/BackLeftSpeedMps", backLeft.getState().speedMetersPerSecond);
        SmartDashboard.putNumber("Drive/BackRightSpeedMps", backRight.getState().speedMetersPerSecond);

        SmartDashboard.putNumber("Drive/FrontLeftTargetSpeedMps", frontLeft.getTargetSpeedMetersPerSecond());
        SmartDashboard.putNumber("Drive/FrontRightTargetSpeedMps", frontRight.getTargetSpeedMetersPerSecond());
        SmartDashboard.putNumber("Drive/BackLeftTargetSpeedMps", backLeft.getTargetSpeedMetersPerSecond());
        SmartDashboard.putNumber("Drive/BackRightTargetSpeedMps", backRight.getTargetSpeedMetersPerSecond());

        SmartDashboard.putNumber("Drive/FrontLeftDriveOutput", frontLeft.getLastDriveOutput());
        SmartDashboard.putNumber("Drive/FrontRightDriveOutput", frontRight.getLastDriveOutput());
        SmartDashboard.putNumber("Drive/BackLeftDriveOutput", backLeft.getLastDriveOutput());
        SmartDashboard.putNumber("Drive/BackRightDriveOutput", backRight.getLastDriveOutput());

        SmartDashboard.putNumber("Drive/FrontLeftTurnOutput", frontLeft.getLastTurnOutput());
        SmartDashboard.putNumber("Drive/FrontRightTurnOutput", frontRight.getLastTurnOutput());
        SmartDashboard.putNumber("Drive/BackLeftTurnOutput", backLeft.getLastTurnOutput());
        SmartDashboard.putNumber("Drive/BackRightTurnOutput", backRight.getLastTurnOutput());

        SmartDashboard.putBoolean("Drive/FrontLeftDriveInverted", frontLeft.isDriveInverted());
        SmartDashboard.putBoolean("Drive/FrontRightDriveInverted", frontRight.isDriveInverted());
        SmartDashboard.putBoolean("Drive/BackLeftDriveInverted", backLeft.isDriveInverted());
        SmartDashboard.putBoolean("Drive/BackRightDriveInverted", backRight.isDriveInverted());

        SmartDashboard.putBoolean("Drive/FrontLeftTurnInverted", frontLeft.isTurnInverted());
        SmartDashboard.putBoolean("Drive/FrontRightTurnInverted", frontRight.isTurnInverted());
        SmartDashboard.putBoolean("Drive/BackLeftTurnInverted", backLeft.isTurnInverted());
        SmartDashboard.putBoolean("Drive/BackRightTurnInverted", backRight.isTurnInverted());

        SmartDashboard.putNumber("Drive/DriveGearRatio", Constants.Drive.DRIVE_GEAR_RATIO);
        SmartDashboard.putNumber("Drive/TurnGearRatio", Constants.Drive.TURN_GEAR_RATIO);
        SmartDashboard.putNumber("Drive/WheelDiameterMeters", Constants.Drive.WHEEL_DIAMETER_METERS);
        SmartDashboard.putNumber("Drive/TrackWidthMeters", Constants.Drive.TRACK_WIDTH_METERS);
        SmartDashboard.putNumber("Drive/WheelBaseMeters", Constants.Drive.WHEEL_BASE_METERS);

        SmartDashboard.putString(
            "Drive/VerificationHint",
            "Check angle sign, drive direction, and measured wheel speed against the displayed inversion flags and gear ratios.");
        SmartDashboard.putString(
            "Drive/OffsetTuningHint",
            "Square wheels, read absolute degrees, convert to radians, update Constants.Drive offsets.");
    }

    private void setModuleStates(SwerveModuleState[] desiredStates) {
        SwerveDriveKinematics.desaturateWheelSpeeds(
            desiredStates,
            Constants.Drive.MAX_SPEED_METERS_PER_SECOND);

        frontLeft.setDesiredState(desiredStates[0]);
        frontRight.setDesiredState(desiredStates[1]);
        backLeft.setDesiredState(desiredStates[2]);
        backRight.setDesiredState(desiredStates[3]);
    }
}
