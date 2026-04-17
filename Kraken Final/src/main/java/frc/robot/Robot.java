package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;

public class Robot extends TimedRobot {

    // Keep the container alive for the lifetime of the robot after it wires bindings.
    @SuppressWarnings("unused")
    private RobotContainer container;

    @Override
    public void robotInit() {
        container = new RobotContainer();
    }
}
