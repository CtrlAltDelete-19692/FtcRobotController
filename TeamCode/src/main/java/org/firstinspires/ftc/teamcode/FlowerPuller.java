package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class FlowerPuller {
    public static final double DOWN_POSITION = 0.0;
    public static final double UP_POSITION = 1.0;
    public static final long MOVE_TIME_MS = 500;

    private final Servo servo;
    private boolean downCommanded;
    private long downCommandedAtMs;

    public FlowerPuller(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(Servo.class, "FlowerPuller");
    }

    public void update(Gamepad gamepad) {
        if (gamepad.dpad_up) {
            setUp();
        } else if (gamepad.dpad_down) {
            setDown();
        }
    }

    public void setUp() {
        if (servo != null) servo.setPosition(UP_POSITION);
        downCommanded = false;
    }

    public void setDown() {
        if (servo != null) servo.setPosition(DOWN_POSITION);
        if (servo != null && !downCommanded) downCommandedAtMs = System.currentTimeMillis();
        downCommanded = servo != null;
    }

    public boolean isDownReady() {
        return downCommanded && System.currentTimeMillis() - downCommandedAtMs >= MOVE_TIME_MS;
    }

    public boolean isConfigured() {
        return servo != null;
    }
}
