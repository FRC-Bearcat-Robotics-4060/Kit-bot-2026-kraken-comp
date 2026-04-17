package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;

import frc.robot.Constants;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ShooterSubsystem extends SubsystemBase {

    private final TalonFX left = new TalonFX(Constants.Shooter.LEFT_ID);
    private final TalonFX right = new TalonFX(Constants.Shooter.RIGHT_ID);

    private final VelocityVoltage request = new VelocityVoltage(0);
    private double target = 0;

    public ShooterSubsystem() {

        TalonFXConfiguration config = new TalonFXConfiguration();

        config.Slot0.kP = Constants.Shooter.kP;
        config.Slot0.kI = Constants.Shooter.kI;
        config.Slot0.kD = Constants.Shooter.kD;
        config.Slot0.kV = Constants.Shooter.kV;

        config.Voltage.PeakForwardVoltage = Constants.Shooter.MAX_VOLTAGE;
        config.Voltage.PeakReverseVoltage = -Constants.Shooter.MAX_VOLTAGE;

        config.CurrentLimits.SupplyCurrentLimit = Constants.Shooter.CURRENT_LIMIT;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        config.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = Constants.Shooter.RAMP_RATE;

        // ✅ ONLY CHANGE (replace setInverted)
        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        left.getConfigurator().apply(config);

        // reuse config safely for right motor
        config = new TalonFXConfiguration();

        config.Slot0.kP = Constants.Shooter.kP;
        config.Slot0.kI = Constants.Shooter.kI;
        config.Slot0.kD = Constants.Shooter.kD;
        config.Slot0.kV = Constants.Shooter.kV;

        config.Voltage.PeakForwardVoltage = Constants.Shooter.MAX_VOLTAGE;
        config.Voltage.PeakReverseVoltage = -Constants.Shooter.MAX_VOLTAGE;

        config.CurrentLimits.SupplyCurrentLimit = Constants.Shooter.CURRENT_LIMIT;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        config.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = Constants.Shooter.RAMP_RATE;

        // opposite direction for right motor
        config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

        right.getConfigurator().apply(config);
    }

    public void setPercent(double percent) {
        double clampedPercent = MathUtil.clamp(percent, 0.0, 100.0);
        double targetRps = clampedPercent / 100.0 * Constants.Shooter.MAX_TARGET_RPS;
        target = targetRps;

        left.setControl(request.withVelocity(targetRps));
        right.setControl(request.withVelocity(targetRps));
    }

    public boolean atSpeed() {
        double current = left.getVelocity().getValueAsDouble();
        return Math.abs(current - target) < Constants.Shooter.TOLERANCE_RPS;
    }

    public void stop() {
        left.stopMotor();
        right.stopMotor();
    }
}
