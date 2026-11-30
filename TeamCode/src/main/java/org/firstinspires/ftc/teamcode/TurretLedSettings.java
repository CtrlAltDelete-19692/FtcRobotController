package org.firstinspires.ftc.teamcode;

// Servo positions for the turret's goBILDA LED. These rarely change during shooting tune-ups.
final class TurretLedSettings {
    static final double RED_POSITION = 0.28;
    static final double BLUE_POSITION = 0.611;
    static final double PURPLE_POSITION = 0.70; // Starting value; verify the shade on the robot.
    static final double GREEN_POSITION = 0.50;
    static final double OFF_POSITION = 0.0;
    static final long BLINK_PERIOD_MS = 300;

    private TurretLedSettings() { }
}
