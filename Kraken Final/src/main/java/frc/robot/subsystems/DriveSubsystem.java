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

    public DriveSubsystem() {
        zeroTurningEncoders();
    }

    public void drive(double xSpeedMetersPerSecond, double ySpeedMetersPerSecond, double omegaRadiansPerSecond) {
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

        SmartDashboard.putNumber("Drive/FrontLeftAbsoluteDegrees", frontLeft.getAbsoluteAngleDegrees());
        SmartDashboard.putNumber("Drive/FrontRightAbsoluteDegrees", frontRight.getAbsoluteAngleDegrees());
        SmartDashboard.putNumber("Drive/BackLeftAbsoluteDegrees", backLeft.getAbsoluteAngleDegrees());
        SmartDashboard.putNumber("Drive/BackRightAbsoluteDegrees", backRight.getAbsoluteAngleDegrees());

        SmartDashboard.putNumber("Drive/FrontLeftRelativeDegrees", frontLeft.getRelativeTurningAngleDegrees());
        SmartDashboard.putNumber("Drive/FrontRightRelativeDegrees", frontRight.getRelativeTurningAngleDegrees());
        SmartDashboard.putNumber("Drive/BackLeftRelativeDegrees", backLeft.getRelativeTurningAngleDegrees());
        SmartDashboard.putNumber("Drive/BackRightRelativeDegrees", backRight.getRelativeTurningAngleDegrees());

        SmartDashboard.putString("Drive/OffsetTuningHint", "Square wheels, read absolute degrees, convert to radians, update Constants.Drive offsets.");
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
