package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import java.util.List;

@TeleOp(name = "BiobuzzTeleOp")

public class BiobuzzTeleOp extends CtrlAltDelOpMode {
    private static final double FLOWER_DRIVER_OVERRIDE_DEADZONE = 0.15;
    public Drive drive;
    private RotatingLauncher pollenLauncher;
    private Intake intake;
    private BallPurge ballPurge;
    private FlowerPuller flowerPuller;
    private FlowerCollectionRoutine flowerRoutine;
    private Limelight3A limelight;
    private BiobuzzTeamSelection team;
    private boolean lastYawResetButton;
    private boolean lastDebugButton;
    private boolean lastFlowerRoutineButton;
    private boolean debugTelemetry;

    @Override
    public void runOpMode() {
        killMotors = false;
        // Initialize Subsystems
        drive = new Drive(hardwareMap, Drive.RobotProfile.BIOBUZZ, false);
        drive.setResetYawOnRightBumper(false);
        intake = new Intake(hardwareMap, DcMotor.Direction.FORWARD);
        intake.enableJamRecovery();
        flowerPuller = new FlowerPuller(hardwareMap);
        pollenLauncher = new RotatingLauncher(hardwareMap, "Pollen");
        pollenLauncher.setFeedIntake(intake);
        flowerRoutine = new FlowerCollectionRoutine(drive, intake, flowerPuller, pollenLauncher, null);
        ballPurge = new BallPurge(intake, pollenLauncher);
        limelight = hardwareMap.tryGet(Limelight3A.class, "Limelight");
        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.start();
        }
        team = new BiobuzzTeamSelection(limelight, telemetry);
        team.select(true);

        TelemetryDashboard dashboard = new TelemetryDashboard(telemetry);

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x) team.select(true);
            if (gamepad1.b) team.select(false);
            intake.updateEnabled(gamepad1, gamepad2);
            updateDebugTelemetry();

            dashboard.addStatus(team.isBlue(), drive.getDriveMode());
            telemetry.addLine("Flywheel speed: gamepad 2 LB / RB");
            telemetry.addLine("Flower routine: gamepad 1 RB after puller is down");
            if (debugTelemetry) {
                telemetry.addData("Intake (Y)", intake.isEnabled() ? "ON" : "OFF");
                telemetry.addLine("Loader (gamepad 2 A/B); purge: hold gamepad 2 LT");
                telemetry.addData("FlowerPuller", flowerPuller.isConfigured() ? "✅ Configured" : "⚠ Missing");
            }
            dashboard.update();
        }

        if (isStopRequested()) return;
        waitForStart();
        flowerPuller.setUp();
        telemetry.clearAll();
        lastYawResetButton = gamepad1.left_bumper;
        lastDebugButton = gamepad2.back || gamepad2.share;
        lastFlowerRoutineButton = gamepad1.right_bumper;

        drive.imu.resetYaw();
        pollenLauncher.startHoming();

        while (opModeIsActive()) {
            if (gamepad1.left_bumper && !lastYawResetButton) drive.imu.resetYaw();
            lastYawResetButton = gamepad1.left_bumper;
            updateDebugTelemetry();

            // Run update() for all subsystems
            LLResult result = limelight == null ? null : limelight.getLatestResult();
            ballPurge.setRunning(gamepad2.left_trigger > TRIGGER_DEADZONE);
            if (!flowerRoutine.isRunning()) drive.update(gamepad1, gamepad2);
            intake.setManualReverse(gamepad1.x || gamepad2.x);
            intake.update(gamepad1, gamepad2);
            flowerPuller.update(gamepad1);
            pollenLauncher.update(gamepad1, gamepad2, result, team.isBlue());
            boolean flowerButton = gamepad1.right_bumper;
            if (flowerButton && !lastFlowerRoutineButton) {
                if (flowerRoutine.isRunning()) flowerRoutine.stop();
                else if (!ballPurge.isRunning() && !intake.isLoaderFeedRequested()
                        && !intake.isManualReversing()) flowerRoutine.start();
            }
            lastFlowerRoutineButton = flowerButton;
            if (flowerRoutine.isRunning() && (isDriverMovingSticks() || ballPurge.isRunning()
                    || intake.isLoaderFeedRequested() || intake.isManualReversing())) flowerRoutine.stop();
            flowerRoutine.update();
            intake.updateHopperStall();

            // Telemetry
            dashboard.addStatus(team.isBlue(), drive.getDriveMode());
            addCompetitionTelemetry();
            if (debugTelemetry) {
                telemetry.addLine();
                telemetry.addLine("SHOOTER / TURRET");
                pollenLauncher.addTelemetry(telemetry);
                telemetry.addLine("LIMELIGHT");
                addLimelightTelemetry(result);
                telemetry.addLine("INTAKE");
                intake.addTelemetry(telemetry);
                telemetry.addLine("DRIVE");
                drive.addDebugTelemetry(telemetry);
            }
            dashboard.update();
        }
        flowerRoutine.stop();
        ballPurge.setRunning(false);
        pollenLauncher.stopTurret();
    }

    private void addCompetitionTelemetry() {
        if (flowerRoutine.isRunning()) telemetry.addLine("🟣 Flower collection running (RB or sticks to cancel)");
        if (ballPurge.isRunning()) telemetry.addLine("↩ Clearing balls (gamepad 2 LT)");
        String intakeStatus = ballPurge.isRunning() ? "↩ Intake" :
                killMotors ? "❌ Intake (Y)" :
                        intake.isManualReversing() ? "↩ Intake (X held)" :
                !intake.isEnabled() ? "❌ Intake (Y)" :
                        intake.isIntakeFeedPauseActive() ? "⏸ Intake (feed pause)" :
                                intake.isReversing() ? "↩ Intake (Y)" : "✅ Intake (Y)";
        String flywheelStatus = killMotors ? "❌ Flywheel" :
                ballPurge.isRunning() ? "↩ Flywheel" : "✅ Flywheel";
        String loaderStatus = !pollenLauncher.hasLoader() ? "⚠ Loader (2: A/B)" :
                ballPurge.isRunning() ? "↩ Loader" :
                        pollenLauncher.isLoaderRunning() ? "✅ Loader (2: A/B)" :
                                intake.isLoaderFeedRequested() ? "⌛ Loader (pulse wait)" : "❌ Loader (2: A/B)";
        String hopperStatus = !intake.hasHopper() ? "⚠ Hopper" :
                ballPurge.isRunning() ? "↩ Hopper" :
                intake.isHopperStalled() ? "⚠ Hopper stalled" :
                        intake.isHopperLoaderOverride() && !intake.isEnabled() ? "✅ Hopper (Loader)" : "";
        telemetry.addLine(intakeStatus + "      " + flywheelStatus + "      " + loaderStatus);
        if (!hopperStatus.isEmpty()) telemetry.addLine(hopperStatus);
        pollenLauncher.addCompetitionTelemetry(telemetry);
    }

    private boolean isDriverMovingSticks() {
        return Math.abs(gamepad1.left_stick_x) > FLOWER_DRIVER_OVERRIDE_DEADZONE
                || Math.abs(gamepad1.left_stick_y) > FLOWER_DRIVER_OVERRIDE_DEADZONE
                || Math.abs(gamepad1.right_stick_x) > FLOWER_DRIVER_OVERRIDE_DEADZONE;
    }

    private void updateDebugTelemetry() {
        boolean debugButton = gamepad2.back || gamepad2.share;
        if (debugButton && !lastDebugButton) debugTelemetry = !debugTelemetry;
        lastDebugButton = debugButton;
    }

    private void addLimelightTelemetry(LLResult result) {
        if (limelight == null) {
            telemetry.addLine("Not configured");
            return;
        }

        if (result == null || !result.isValid()) {
            telemetry.addLine("No valid result");
            return;
        }

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            telemetry.addLine("No AprilTags detected");
            return;
        }

        telemetry.addData("Selected tx", "%.1f deg", result.getTx());
        for (LLResultTypes.FiducialResult tag : tags) {
            String rejection = pollenLauncher.getTagRejectionReason(tag, team.isBlue());
            telemetry.addData("Tag " + tag.getFiducialId() + " tx", "%.1f deg",
                    tag.getTargetXDegrees());
            telemetry.addData("Tag " + tag.getFiducialId() + " height", "%.1f in (must be > %.0f)",
                    pollenLauncher.getTagHeightInches(tag),
                    RotatingLauncher.MIN_TARGET_HEIGHT_INCHES);
            telemetry.addData("Tag " + tag.getFiducialId() + " tracking", rejection == null ? "Eligible" : rejection);
        }
    }
}
