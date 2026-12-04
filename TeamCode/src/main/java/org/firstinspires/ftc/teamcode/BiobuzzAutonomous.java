package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name = "BiobuzzAutonomous")
public class BiobuzzAutonomous extends CtrlAltDelOpMode {
    private static final long SHOOT_READY_TIMEOUT_MS = 4000;
    private static final long INITIAL_TAG_WAIT_TIMEOUT_MS = 15000; // Shoot Second: wait for teammates to tip the hive.
    private static final long FEED_MS_PER_BALL = 1000;
    private static final long FORWARD_MS_PER_FOOT = FlowerCollectionRoutine.FORWARD_MS_PER_FOOT;
    private static final long STRAFE_MS_PER_FOOT = 310;
    private static final long FLOWER_PULLER_MOVE_MS = FlowerPuller.MOVE_TIME_MS;
    private static final long FLOWER_COLLECTION_PAUSE_MS = 500;
    private static final long BALL_PURGE_MS = 750;
    private static final long POST_COLLECTION_TAG_CHECK_MS = 150;
    private static final double POST_COLLECTION_TURRET_RIGHT_POWER = 0.20;
    private static final long RETURN_TURRET_LEFT_MS = 100;
    private static final double RETURN_TURRET_LEFT_POWER = 0.20;

    private Drive drive;
    private AutonomousDriveCommands autoDrive;
    private Intake intake;
    private FlowerPuller flowerPuller;
    private FlowerCollectionRoutine flowerRoutine;
    private RotatingLauncher launcher;
    private BallPurge ballPurge;
    private Limelight3A limelight;
    private BiobuzzTeamSelection team;
    private int ballCount = 7;
    private boolean shootFirst = true;
    private boolean lastCountLeft;
    private boolean lastCountRight;
    private boolean shootingActive;
    private boolean returnFlywheelRamping;
    private boolean initialTagWaitTimedOut;
    private boolean collectionActive;
    private long ballPurgeEndTimeMs;
    private double fixedFeedVelocity = Double.NaN;
    private enum WaitMode { ELAPSED, FEED_CYCLE }
    private enum ShotStart { WAITING, READY, TIMED_OUT }
    private ShotStart shotStart = ShotStart.WAITING;

    @Override
    public void runOpMode() {
        killMotors = false;
        drive = new Drive(hardwareMap, Drive.RobotProfile.BIOBUZZ, false);
        autoDrive = new AutonomousDriveCommands(this, drive);
        intake = new Intake(hardwareMap, DcMotor.Direction.FORWARD);
        intake.disableJamDetection();
        flowerPuller = new FlowerPuller(hardwareMap);
        launcher = new RotatingLauncher(hardwareMap, "Pollen");
        launcher.setFeedIntake(intake);
        flowerRoutine = new FlowerCollectionRoutine(drive, intake, flowerPuller, launcher,
                this::updateNonShootingAim);
        ballPurge = new BallPurge(intake, launcher);
        limelight = hardwareMap.tryGet(Limelight3A.class, "Limelight");
        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.start();
        }
        team = new BiobuzzTeamSelection(limelight, telemetry);
        team.select(true);
        autoDrive.setPeriodicUpdate(this::updateNonShootingAim);

        TelemetryDashboard dashboard = new TelemetryDashboard(telemetry);
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x) team.select(true);
            if (gamepad1.b) team.select(false);
            if (gamepad1.dpad_up) shootFirst = true;
            if (gamepad1.dpad_down) shootFirst = false;
            if (gamepad1.dpad_left && !lastCountLeft) ballCount--;
            if (gamepad1.dpad_right && !lastCountRight) ballCount++;
            lastCountLeft = gamepad1.dpad_left;
            lastCountRight = gamepad1.dpad_right;
            if (ballCount < 0) {
                ballCount = 0;
            } else if (ballCount > 8) {
                ballCount = 8;
            }

            dashboard.addStatus(team.isBlue(), drive.getDriveMode());
            telemetry.addData("Program", (shootFirst ? "Shoot First" : "Shoot Second")
                    + "          (d-pad up / down)");
            telemetry.addData("Balls", ballCount + "          (d-pad left / right)");
            telemetry.addLine();
            telemetry.addLine();
            telemetry.addLine();
            telemetry.addLine();
            telemetry.addLine();
            telemetry.addData("Hopper", intake.hasHopper() ? "✅ Configured" : "⚠ Missing");
            telemetry.addData("Loader", launcher.hasLoader() ? "✅ Configured" : "⚠ Missing");
            telemetry.addData("FlowerPuller", flowerPuller.isConfigured() ? "✅ Configured" : "⚠ Missing");
            dashboard.update();
        }

        if (isStopRequested()) return;
        waitForStart();
        flowerPuller.setUp();
        telemetry.clearAll();

        try {
            drive.imu.resetYaw();
            autoDrive.stop();
            if (!intake.hasHopper()) {
                telemetry.addLine("Cannot collect: Hopper is not configured.");
                telemetry.update();
                return;
            }
            if (!shootInitialBalls()) return;
            if (!flowerPuller.isConfigured()) {
                telemetry.addLine("FlowerPuller missing; collection skipped.");
                telemetry.update();
                return;
            }
            if (!approachFlower() || !collectFromFlower() || !finishRoute()) return;

            drive.imu.resetYaw();

            telemetry.addLine("Autonomous route complete");
            telemetry.update();
        } finally {
            returnFlywheelRamping = false;
            flowerRoutine.stop();
            ballPurgeEndTimeMs = 0;
            ballPurge.setRunning(false);
            collectionActive = false;
            launcher.setLoaderRunning(false);
            intake.setCollectionRunning(false);
            launcher.stopLauncher();
            launcher.stopTurret();
            flowerPuller.setUp();
            autoDrive.stop();
        }
    }

    private boolean shootInitialBalls() {
        if (ballCount == 0) {
            telemetry.addLine("0 balls selected; continuing to the flower.");
            telemetry.update();
            return true;
        }
        if (!launcher.hasLoader()) {
            telemetry.addLine("Cannot shoot: Loader is not configured.");
            telemetry.update();
            return false;
        }
        if (!shootBalls(ballCount, !shootFirst)) {
            if (initialTagWaitTimedOut && opModeIsActive() && !killMotors) {
                telemetry.addLine("No upright hive tag; skipping shooting and collection.");
                telemetry.update();
                if (!backward(1) || !autoDrive.turnToHeading(90) || !backward(2)) return false;
            }
            return false; // The fallback ends auto instead of continuing to the flower.
        }
        ballPurge.setRunning(true);
        ballPurgeEndTimeMs = System.currentTimeMillis() + BALL_PURGE_MS;
        return opModeIsActive();
    }

    private void updateBallPurge() {
        if (ballPurgeEndTimeMs != 0
                && (killMotors || System.currentTimeMillis() >= ballPurgeEndTimeMs)) {
            ballPurgeEndTimeMs = 0;
            ballPurge.setRunning(false);
        }
    }

    private boolean approachFlower() {
        if (!shootFirst) return backward(1.2) && strafeRight(1.7);
        double rightMs = 4.5 * STRAFE_MS_PER_FOOT;
        double forwardMs = 1.4 * FORWARD_MS_PER_FOOT;
        double durationMs = rightMs + forwardMs;
        // Scale the blend below the wheel cap so clipping cannot erase the small forward component.
        autoDrive.driveForTime(Drive.AUTO_SPEED * rightMs / durationMs,
                Drive.AUTO_SPEED * forwardMs / durationMs, 0, durationMs, 1);
        return opModeIsActive() && !killMotors;
    }

    private boolean collectFromFlower() {
        flowerPuller.setDown();
        if (!waitForElapsed(FLOWER_PULLER_MOVE_MS, "Lowering FlowerPuller")) return false;
        collectionActive = true;
        intake.setCollectionRunning(true);
        if (!runFlowerCollectionRoutine()) return false;
        if (!waitForElapsed(FLOWER_COLLECTION_PAUSE_MS, "Collecting pollen")) return false;
        if (!backward(0.5)) return false;
        flowerPuller.setUp();
        return waitForElapsed(FLOWER_PULLER_MOVE_MS, "Raising FlowerPuller");
    }

    private boolean finishRoute() {
        if (shootFirst) {
            if (!opModeIsActive() || killMotors) return false;

            if (!strafeLeft(3)) return false;
            boolean hiveStillVisible = checkHiveAfterCollection();
            if (hiveStillVisible && ballCount > 0) {
                returnFlywheelRamping = true;
                collectionActive = false;
                intake.setCollectionRunning(false);
                if (!shootBalls(ballCount) && (!opModeIsActive() || killMotors)) return false;
            }
            return strafeRight(8.5) && autoDrive.turnToHeading(180) && backward(1);
        }
        // Move to the park-zone shooting position with the flywheel already ramping.
        returnFlywheelRamping = ballCount > 0;
        updateNonShootingAim();
        // Yaw was reset at auto start while facing the wall; correct collection-induced drift.
        if (!autoDrive.turnToHeading(0) || !strafeLeft(3.4) || !backward(0.3)) return false;
        collectionActive = false;
        intake.setCollectionRunning(false);
        if (ballCount > 0 && !nudgeTurretLeftBeforeShooting()) return false;
        if (ballCount > 0 && !shootBalls(ballCount)
                && (!opModeIsActive() || killMotors)) return false;
        return autoDrive.turnToHeading(90);
    }

    private boolean nudgeTurretLeftBeforeShooting() {
        long start = System.currentTimeMillis();
        try {
            launcher.setAutonomousTurretPower(RETURN_TURRET_LEFT_POWER);
            while (opModeIsActive() && !killMotors
                    && System.currentTimeMillis() - start < RETURN_TURRET_LEFT_MS) {
                // Do not run passive aiming here; it would overwrite the manual turret command.
                updateBallPurge();
                idle();
            }
            return opModeIsActive() && !killMotors;
        } finally {
            launcher.stopTurret();
        }
    }

    private boolean checkHiveAfterCollection() {
        long start = System.currentTimeMillis();
        boolean sawEligibleTag = false;
        try {
            launcher.setAutonomousTurretPower(-POST_COLLECTION_TURRET_RIGHT_POWER);
            while (opModeIsActive() && !killMotors
                    && System.currentTimeMillis() - start < POST_COLLECTION_TAG_CHECK_MS) {
                updateBallPurge();
                if (collectionActive) intake.setCollectionRunning(true);
                sawEligibleTag |= launcher.hasEligibleAimingTag(
                        limelight == null ? null : limelight.getLatestResult(), team.isBlue());
                idle();
            }
            if (opModeIsActive() && !killMotors) {
                sawEligibleTag |= launcher.hasEligibleAimingTag(
                        limelight == null ? null : limelight.getLatestResult(), team.isBlue());
            }
            return sawEligibleTag;
        } finally {
            launcher.stopTurret();
        }
    }

    private boolean shootBalls(int count) {
        return shootBalls(count, false, true);
    }

    private boolean shootBalls(int count, boolean requireInitialTag) {
        return shootBalls(count, requireInitialTag, false);
    }

    private boolean shootBalls(int count, boolean requireInitialTag, boolean requireTagAtFeedStart) {
        initialTagWaitTimedOut = false;
        returnFlywheelRamping = false; // Shooting takes over the already-running flywheel.
        fixedFeedVelocity = Double.NaN;
        shotStart = ShotStart.WAITING;
        launcher.startAutonomousAiming();
        shootingActive = true;
        try {
            if (!waitForShotReadyOrTimeout()) return false;
            if (requireInitialTag && !waitForInitialShootingTag()) return false;
            if (requireTagAtFeedStart) {
                updateShooting(); // Recheck immediately before feeding; never use no-tag fallback for this batch.
                if (!launcher.isAimingTargetVisible()) {
                    telemetry.addLine("No eligible tag; skipping collected pollen shots.");
                    telemetry.update();
                    return false;
                }
            }

            fixedFeedVelocity = launcher.launcherVelocity;
            intake.setHopperAfterReverseForwardEnabled(true);
            launcher.setLoaderRunning(true);
            long feedDurationMs = Intake.HOPPER_LOADER_FEED_CYCLE_ENABLED
                    ? Intake.HOPPER_LOADER_CYCLE_MS * count // Let the final cycle finish without staging another ball.
                    : FEED_MS_PER_BALL * count;
            if (!waitForFeedCycles(feedDurationMs, "Feeding " + count + " balls")) return false;
            return true;
        } finally {
            shootingActive = false;
            fixedFeedVelocity = Double.NaN;
            launcher.setLoaderRunning(false);
            intake.setCollectionRunning(false);
            intake.setHopperAfterReverseForwardEnabled(true);
            launcher.stopTurret();
            launcher.stopLauncher();
        }
    }

    private boolean forward(double feet) {
        autoDrive.forward(feet * FORWARD_MS_PER_FOOT, 1);
        return opModeIsActive();
    }

    private boolean runFlowerCollectionRoutine() {
        if (!flowerRoutine.start()) return false;
        try {
            while (opModeIsActive() && flowerRoutine.isRunning()) {
                flowerRoutine.update();
                idle();
            }
            return opModeIsActive() && flowerRoutine.isComplete();
        } finally {
            flowerRoutine.stop();
        }
    }

    private boolean collectionMove(double strafe, double forward, double durationMs, double speedScale) {
        long start = System.currentTimeMillis();
        try {
            while (opModeIsActive() && !killMotors && System.currentTimeMillis() - start < durationMs) {
                updateNonShootingAim();
                intake.setCollectionRunning(true);
                intake.updateHopperStall();
                drive.driveCommand(strafe, forward, 0, speedScale);
                idle();
            }
        } finally {
            autoDrive.stop();
        }
        return opModeIsActive() && !killMotors;
    }

    private boolean backward(double feet) {
        if (collectionActive) return collectionMove(0, -1, feet * FORWARD_MS_PER_FOOT, 1.0);
        autoDrive.backward(feet * FORWARD_MS_PER_FOOT, 1);
        return opModeIsActive();
    }

    private boolean strafeRight(double feet) {
        autoDrive.strafeRight(feet * STRAFE_MS_PER_FOOT, 1);
        return opModeIsActive();
    }

    private boolean strafeLeft(double feet) {
        if (collectionActive) return collectionMove(-1, 0, feet * STRAFE_MS_PER_FOOT, 1.0);
        autoDrive.strafeLeft(feet * STRAFE_MS_PER_FOOT, 1);
        return opModeIsActive();
    }

    private boolean waitForShotReadyOrTimeout() {
        long start = System.currentTimeMillis();
        while (opModeIsActive()
                && System.currentTimeMillis() - start < SHOOT_READY_TIMEOUT_MS) {
            updateShooting();
            if (launcher.readyToLaunch) {
                shotStart = ShotStart.READY;
                telemetry.addData("Shot start", "Ready");
                telemetry.update();
                return true;
            }
            telemetry.addData("Shot start", "Waiting for ready");
            launcher.addCompetitionTelemetry(telemetry);
            telemetry.update();
            idle();
        }
        if (opModeIsActive()) {
            shotStart = ShotStart.TIMED_OUT;
            telemetry.addData("Shot start", "Timed out after %d ms; shooting at current speed",
                    SHOOT_READY_TIMEOUT_MS);
            telemetry.update();
        }
        return opModeIsActive();
    }

    private boolean waitForInitialShootingTag() {
        long start = System.currentTimeMillis();
        while (opModeIsActive() && !killMotors) {
            updateShooting(); // Keep the flywheel ramping and apply the normal tag eligibility filters.
            if (launcher.isAimingTargetVisible()) return true;
            if (System.currentTimeMillis() - start >= INITIAL_TAG_WAIT_TIMEOUT_MS) {
                initialTagWaitTimedOut = true;
                return false;
            }
            telemetry.addData("Autonomous", "Waiting for upright hive tag (%.1f / %.1f s)",
                    (System.currentTimeMillis() - start) / 1000.0, INITIAL_TAG_WAIT_TIMEOUT_MS / 1000.0);
            launcher.addCompetitionTelemetry(telemetry);
            telemetry.update();
            idle();
        }
        return false;
    }

    private void updateShooting() {
        launcher.updateAutonomousShooting(limelight == null ? null : limelight.getLatestResult(),
                team.isBlue(), fixedFeedVelocity);
    }

    private void updateNonShootingAim() {
        updateBallPurge(); // Serviced during timed moves, IMU turns, waits, and collection updates.
        if (!shootingActive) {
            if (returnFlywheelRamping) {
                launcher.updateAutonomousFlywheelRamp(
                        limelight == null ? null : limelight.getLatestResult(), team.isBlue());
            } else {
                launcher.updateVisibleTagTracking(limelight == null ? null : limelight.getLatestResult(), team.isBlue());
            }
        }
    }

    private boolean waitForElapsed(long durationMs, String phase) {
        return waitForDuration(durationMs, phase, WaitMode.ELAPSED);
    }

    private boolean waitForFeedCycles(long durationMs, String phase) {
        return waitForDuration(durationMs, phase, WaitMode.FEED_CYCLE);
    }

    private boolean waitForDuration(long durationMs, String phase, WaitMode mode) {
        boolean pulseHopper = mode == WaitMode.FEED_CYCLE;
        long start = System.currentTimeMillis();
        while (opModeIsActive() && (pulseHopper ? intake.getLoaderFeedElapsedMs()
                : System.currentTimeMillis() - start) < durationMs) {
            if (pulseHopper) intake.setHopperAfterReverseForwardEnabled(
                    intake.getLoaderFeedElapsedMs() < durationMs - Intake.HOPPER_LOADER_CYCLE_MS);
            if (shootingActive) {
                updateShooting();
                launcher.setLoaderRunning(true);
            } else {
                updateNonShootingAim();
            }
            if (collectionActive && !killMotors) intake.setCollectionRunning(true);
            intake.updateHopperStall();
            telemetry.addData("Autonomous", phase);
            if (intake.isHopperStalled()) telemetry.addLine("Hopper stalled; feed stopped");
            if (shootingActive) {
                telemetry.addData("Shot start", shotStart == ShotStart.READY ? "Ready" : "Timed out");
                launcher.addCompetitionTelemetry(telemetry);
                if (launcher.isUsingNoTagFallback()) telemetry.addData("No tag", "Using %.1f ft shooting speed",
                        RotatingLauncher.NO_TAG_DISTANCE_FEET);
            } else {
                telemetry.addData("Flywheel", "%.0f / %.0f ticks/s",
                        launcher.launcher.getVelocity(), launcher.launcherVelocity);
            }
            telemetry.update();
            idle();
        }
        return opModeIsActive();
    }

}
