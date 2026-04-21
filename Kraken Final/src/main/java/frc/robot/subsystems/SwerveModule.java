package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Constants;

public class SwerveModule {

    private final SparkMax driveMotor;
    private final SparkMax turnMotor;
    private final CANcoder absoluteEncoder;
    private final RelativeEncoder driveEncoder;
    private final RelativeEncoder turnEncoder;
    private final PIDController turnController =
        new PIDController(Constants.Drive.TURN_kP, Constants.Drive.TURN_kI, Constants.Drive.TURN_kD);
    private final Constants.Drive.ModuleConfig moduleConfig;
    private SwerveModuleState lastDesiredState = new SwerveModuleState();
    private double lastDriveOutput;
    private double lastTurnOutput;

    public SwerveModule(Constants.Drive.ModuleConfig moduleConfig) {
        this.moduleConfig = moduleConfig;
        driveMotor = createMotor(
            moduleConfig.driveMotorId,
            moduleConfig.driveInverted,
            Constants.Drive.DRIVE_CURRENT_LIMIT);
        turnMotor = createMotor(
            moduleConfig.turnMotorId,
            moduleConfig.turnInverted,
            Constants.Drive.TURN_CURRENT_LIMIT);
        absoluteEncoder = new CANcoder(moduleConfig.absoluteEncoderId);

        driveEncoder = driveMotor.getEncoder();
        turnEncoder = turnMotor.getEncoder();

        turnController.enableContinuousInput(-Math.PI, Math.PI);
    }

    public void setDesiredState(SwerveModuleState desiredState) {
        if (Math.abs(desiredState.speedMetersPerSecond) < Constants.Drive.MIN_MODULE_SPEED_METERS_PER_SECOND) {
            lastDesiredState = new SwerveModuleState(0.0, Rotation2d.fromRadians(getAbsoluteAngleRadians()));
            lastDriveOutput = 0.0;
            lastTurnOutput = 0.0;
            driveMotor.set(0.0);
            turnMotor.set(0.0);
            return;
        }

        Rotation2d currentAngle = Rotation2d.fromRadians(getAbsoluteAngleRadians());
        SwerveModuleState optimizedState =
            new SwerveModuleState(desiredState.speedMetersPerSecond, desiredState.angle);
        optimizedState.optimize(currentAngle);
        lastDesiredState = optimizedState;

        double driveOutput =
            optimizedState.speedMetersPerSecond / Constants.Drive.MAX_SPEED_METERS_PER_SECOND;
        double turnOutput =
            turnController.calculate(currentAngle.getRadians(), optimizedState.angle.getRadians());

        lastDriveOutput = MathUtil.clamp(driveOutput, -1.0, 1.0);
        lastTurnOutput = MathUtil.clamp(turnOutput, -1.0, 1.0);

        driveMotor.set(lastDriveOutput);
        turnMotor.set(lastTurnOutput);
    }

    public SwerveModuleState getState() {
        return new SwerveModuleState(
            getDriveVelocityMetersPerSecond(),
            Rotation2d.fromRadians(getAbsoluteAngleRadians()));
    }

    public double getAbsoluteAngleDegrees() {
        return Math.toDegrees(getAbsoluteAngleRadians());
    }

    public double getRelativeTurningAngleDegrees() {
        double moduleRotations = turnEncoder.getPosition() / Constants.Drive.TURN_GEAR_RATIO;
        return Math.toDegrees(MathUtil.angleModulus(moduleRotations * 2.0 * Math.PI));
    }

    public double getTargetAngleDegrees() {
        return lastDesiredState.angle.getDegrees();
    }

    public double getTargetSpeedMetersPerSecond() {
        return lastDesiredState.speedMetersPerSecond;
    }

    public double getAngleErrorDegrees() {
        return Math.toDegrees(
            MathUtil.angleModulus(lastDesiredState.angle.getRadians() - getAbsoluteAngleRadians()));
    }

    public double getLastDriveOutput() {
        return lastDriveOutput;
    }

    public double getLastTurnOutput() {
        return lastTurnOutput;
    }

    public int getDriveMotorId() {
        return moduleConfig.driveMotorId;
    }

    public int getTurnMotorId() {
        return moduleConfig.turnMotorId;
    }

    public int getAbsoluteEncoderId() {
        return moduleConfig.absoluteEncoderId;
    }

    public boolean isDriveInverted() {
        return moduleConfig.driveInverted;
    }

    public boolean isTurnInverted() {
        return moduleConfig.turnInverted;
    }

    public void zeroTurningEncoder() {
        double moduleRotations = getAbsoluteAngleRadians() / (2.0 * Math.PI);
        turnEncoder.setPosition(moduleRotations * Constants.Drive.TURN_GEAR_RATIO);
    }

    public void stop() {
        driveMotor.stopMotor();
        turnMotor.stopMotor();
        lastDriveOutput = 0;
        lastTurnOutput = 0;
    }

    private SparkMax createMotor(int motorId, boolean inverted, int currentLimit) {
        SparkMax motor = new SparkMax(motorId, MotorType.kBrushless);

        SparkMaxConfig config = new SparkMaxConfig();
        config
            .inverted(inverted)
            .idleMode(IdleMode.kBrake)
            .smartCurrentLimit(currentLimit);

        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        return motor;
    }

    private double getDriveVelocityMetersPerSecond() {
        double wheelRotationsPerMinute = driveEncoder.getVelocity() / Constants.Drive.DRIVE_GEAR_RATIO;
        double wheelCircumference = Math.PI * Constants.Drive.WHEEL_DIAMETER_METERS;
        return wheelRotationsPerMinute * wheelCircumference / 60.0;
    }

    private double getAbsoluteAngleRadians() {
        double absoluteRotations = absoluteEncoder.getAbsolutePosition().refresh().getValueAsDouble();
        double angleRadians = (absoluteRotations * 2.0 * Math.PI) - moduleConfig.absoluteEncoderOffsetRadians;
        return MathUtil.angleModulus(angleRadians);
    }
}
