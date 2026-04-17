package frc.robot;

import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.IntakeSubsystem;

import frc.robot.commands.ShootWhenReady;
import frc.robot.commands.AutoShootDistance;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;

public class RobotContainer {

    private final ShooterSubsystem shooter = new ShooterSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();

    private final XboxController controller = new XboxController(0);

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {

        new JoystickButton(controller, XboxController.Button.kA.value)
            .whileTrue(new ShootWhenReady(shooter, intake, 50));

        new JoystickButton(controller, XboxController.Button.kB.value)
            .whileTrue(new AutoShootDistance(shooter, intake, 3.0));
    }
}