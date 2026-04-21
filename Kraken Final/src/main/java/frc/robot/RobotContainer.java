package frc.robot;

import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.IntakeSubsystem;

import frc.robot.commands.ShootWhenReady;
import frc.robot.commands.AutoShootDistance;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;

public class RobotContainer {

    private final DriveSubsystem drive = new DriveSubsystem();
    private final ShooterSubsystem shooter = new ShooterSubsystem();
    private final IntakeSubsystem intake = new IntakeSubsystem();

    private final XboxController controller = new XboxController(0);
    private final SlewRateLimiter xLimiter = new SlewRateLimiter(Constants.Drive.TRANSLATION_SLEW_RATE);
    private final SlewRateLimiter yLimiter = new SlewRateLimiter(Constants.Drive.TRANSLATION_SLEW_RATE);
    private final SlewRateLimiter omegaLimiter = new SlewRateLimiter(Constants.Drive.ROTATION_SLEW_RATE);

    public RobotContainer() {
        configureDefaultCommands();
        configureBindings();
    }

    private void configureDefaultCommands() {
        drive.setDefaultCommand(new RunCommand(
            () -> {
                double xCommand =
                    -MathUtil.applyDeadband(controller.getLeftY(), Constants.OI.DEADBAND)
                        * Constants.Drive.MAX_SPEED_METERS_PER_SECOND;
                double yCommand =
                    -MathUtil.applyDeadband(controller.getLeftX(), Constants.OI.DEADBAND)
                        * Constants.Drive.MAX_SPEED_METERS_PER_SECOND;
                double omegaCommand =
                    -MathUtil.applyDeadband(controller.getRightX(), Constants.OI.DEADBAND)
                        * Constants.Drive.MAX_ANGULAR_SPEED_RADIANS_PER_SECOND;

                boolean translationIdle =
                    Math.abs(controller.getLeftY()) < Constants.OI.IDLE_DEADBAND
                        && Math.abs(controller.getLeftX()) < Constants.OI.IDLE_DEADBAND;
                boolean rotationIdle = Math.abs(controller.getRightX()) < Constants.OI.IDLE_DEADBAND;
                boolean commandIsIdle = translationIdle && rotationIdle;

                if (commandIsIdle) {
                    xLimiter.reset(0.0);
                    yLimiter.reset(0.0);
                    omegaLimiter.reset(0.0);
                    drive.stop();
                    return;
                }

                drive.drive(
                    Math.abs(xCommand) < Constants.Drive.MIN_COMMAND_SPEED_METERS_PER_SECOND
                        ? 0.0
                        : xLimiter.calculate(xCommand),
                    Math.abs(yCommand) < Constants.Drive.MIN_COMMAND_SPEED_METERS_PER_SECOND
                        ? 0.0
                        : yLimiter.calculate(yCommand),
                    Math.abs(omegaCommand) < Constants.Drive.MIN_COMMAND_OMEGA_RADIANS_PER_SECOND
                        ? 0.0
                        : omegaLimiter.calculate(omegaCommand));
            },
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
