package frc.robot.commands;

import frc.robot.ShooterMap;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.IntakeSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class AutoShootDistance extends Command {

    private final ShooterSubsystem shooter;
    private final IntakeSubsystem intake;
    private final double distance;

    private double percent;

    public AutoShootDistance(ShooterSubsystem shooter, IntakeSubsystem intake, double distance) {
        this.shooter = shooter;
        this.intake = intake;
        this.distance = distance;

        addRequirements(shooter, intake);
    }

    @Override
    public void initialize() {
        percent = ShooterMap.getPercentFromDistance(distance);
    }

    @Override
    public void execute() {

        shooter.setPercent(percent);

        if (shooter.atSpeed()) {
            intake.run();
        } else {
            intake.stop();
        }
    }

    @Override
    public void end(boolean interrupted) {
        shooter.stop();
        intake.stop();
    }
}
