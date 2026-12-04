package org.firstinspires.ftc.teamcode;

/** Runs the same flower approach and shake in TeleOp and autonomous without blocking the drive loop. */
public class FlowerCollectionRoutine {
    public static final long FORWARD_MS_PER_FOOT = 270; // Timed drive estimate; tune on the robot.
    private static final double FORWARD_FEET = 1.0;
    private static final double BACK_OFF_FEET = 0.2;
    private static final double FINAL_BACK_FEET = 0.2;
    private static final double SHAKE_INCHES = 3.0;
    private static final int SHAKE_CYCLES = 5;
    private static final double SPEED_SCALE = 0.5;
    private static final double TIME_TRIM = 1.0;

    private enum Phase { IDLE, FORWARD, BACK_OFF, SHAKE_FORWARD, SHAKE_BACKWARD, FINAL_BACK }

    private final Drive drive;
    private final Intake intake;
    private final FlowerPuller puller;
    private final RotatingLauncher launcher;
    private final Runnable periodicUpdate;
    private Phase phase = Phase.IDLE;
    private long phaseStartMs;
    private int completedShakes;
    private boolean completed;

    public FlowerCollectionRoutine(Drive drive, Intake intake, FlowerPuller puller,
                                   RotatingLauncher launcher, Runnable periodicUpdate) {
        this.drive = drive;
        this.intake = intake;
        this.puller = puller;
        this.launcher = launcher;
        this.periodicUpdate = periodicUpdate;
    }

    public boolean start() {
        if (isRunning() || !puller.isDownReady() || CtrlAltDelOpMode.killMotors) return false;
        completedShakes = 0;
        completed = false;
        phase = Phase.FORWARD;
        phaseStartMs = System.currentTimeMillis();
        launcher.setFlowerCollectionActive(true);
        return true;
    }

    public boolean isRunning() {
        return phase != Phase.IDLE;
    }

    public boolean isComplete() {
        return completed;
    }

    public void update() {
        if (!isRunning()) return;
        if (!puller.isDownReady() || CtrlAltDelOpMode.killMotors) {
            stop();
            return;
        }
        if (periodicUpdate != null) periodicUpdate.run();

        long now = System.currentTimeMillis();
        if (now - phaseStartMs >= phaseDurationMs()) {
            advance(now);
            if (!isRunning()) return;
        }

        intake.setCollectionRunning(true);
        intake.updateHopperStall();
        drive.driveCommand(0, direction(), 0, speedScale());
    }

    public void stop() {
        if (!isRunning()) return;
        phase = Phase.IDLE;
        drive.driveCommand(0, 0, 0);
        launcher.setFlowerCollectionActive(false);
    }

    private long phaseDurationMs() {
        double feet = phase == Phase.FORWARD ? FORWARD_FEET
                : phase == Phase.BACK_OFF ? BACK_OFF_FEET
                : phase == Phase.FINAL_BACK ? FINAL_BACK_FEET : SHAKE_INCHES / 12.0;
        return Math.round(feet * FORWARD_MS_PER_FOOT / speedScale() * TIME_TRIM);
    }

    private double speedScale() {
        return phase == Phase.BACK_OFF || phase == Phase.FINAL_BACK ? 1.0 : SPEED_SCALE;
    }

    private double direction() {
        return phase == Phase.FORWARD || phase == Phase.SHAKE_FORWARD ? 1 : -1;
    }

    private void advance(long now) {
        switch (phase) {
            case FORWARD: phase = Phase.BACK_OFF; break;
            case BACK_OFF: phase = SHAKE_CYCLES > 0 ? Phase.SHAKE_FORWARD : Phase.FINAL_BACK; break;
            case SHAKE_FORWARD: phase = Phase.SHAKE_BACKWARD; break;
            case SHAKE_BACKWARD:
                completedShakes++;
                phase = completedShakes < SHAKE_CYCLES ? Phase.SHAKE_FORWARD : Phase.FINAL_BACK;
                break;
            case FINAL_BACK:
                completed = true;
                stop();
                return;
            default: return;
        }
        phaseStartMs = now;
    }
}
