package frc.robot.commands;

import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.IntakeSubsystem;

import edu.wpi.first.wpilibj2.command.Command;

public class ShootWhenReady extends Command {

    private final ShooterSubsystem shooter;
    private final IntakeSubsystem intake;
    private final double speed;

    public ShootWhenReady(ShooterSubsystem shooter, IntakeSubsystem intake, double speed) {
        this.shooter = shooter;
        this.intake = intake;
        this.speed = speed;

        addRequirements(shooter, intake);
    }

    @Override
    public void execute() {

        shooter.setSpeed(speed);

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