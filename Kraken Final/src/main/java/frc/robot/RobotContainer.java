package frc.robot;

import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.IntakeSubsystem;

import frc.robot.commands.ShootWhenReady;
import frc.robot.commands.AutoShootDistance;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;

public class RobotContainer {

    private final DriveSubsystem drive = new DriveSubsystem();
    private final ShooterSubsystem shooter = new ShooterSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();

    private final XboxController controller = new XboxController(0);

    public RobotContainer() {
        configureDefaultCommands();
        configureBindings();
    }

    private void configureDefaultCommands() {
        drive.setDefaultCommand(new RunCommand(
            () -> drive.drive(
                -MathUtil.applyDeadband(controller.getLeftY(), Constants.OI.DEADBAND)
                    * Constants.Drive.MAX_SPEED_METERS_PER_SECOND,
                -MathUtil.applyDeadband(controller.getLeftX(), Constants.OI.DEADBAND)
                    * Constants.Drive.MAX_SPEED_METERS_PER_SECOND,
                -MathUtil.applyDeadband(controller.getRightX(), Constants.OI.DEADBAND)
                    * Constants.Drive.MAX_ANGULAR_SPEED_RADIANS_PER_SECOND),
            drive));
    }

    private void configureBindings() {

        new JoystickButton(controller, XboxController.Button.kA.value)
            .whileTrue(new ShootWhenReady(shooter, intake, 75));

        new JoystickButton(controller, XboxController.Button.kB.value)
            .whileTrue(new AutoShootDistance(shooter, intake, 3.0));

        new JoystickButton(controller, XboxController.Button.kY.value)
            .onTrue(new InstantCommand(drive::zeroTurningEncoders, drive));
    }
}
