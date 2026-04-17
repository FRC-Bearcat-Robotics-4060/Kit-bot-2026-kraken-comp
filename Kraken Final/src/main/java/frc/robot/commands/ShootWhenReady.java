package frc.robot.commands;

import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.IntakeSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class ShootWhenReady extends Command {

    private final ShooterSubsystem shooter;
    private final IntakeSubsystem intake;
    private final double percent;

    public ShootWhenReady(ShooterSubsystem shooter, IntakeSubsystem intake, double percent) {
        this.shooter = shooter;
        this.intake = intake;
        this.percent = percent;

        addRequirements(shooter, intake);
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
