package frc.robot;

public class ShooterMap {

    public static double getPercentFromDistance(double distanceMeters) {

        if (distanceMeters < 1.5) return 35;
        if (distanceMeters < 3.0) return 45;
        if (distanceMeters < 4.5) return 55;

        return 100;
    }
}
