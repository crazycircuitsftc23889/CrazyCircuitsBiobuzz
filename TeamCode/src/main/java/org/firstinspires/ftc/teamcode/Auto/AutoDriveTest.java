package org.firstinspires.ftc.teamcode.Auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;

//Drivetrain auto pathing
//just drivetrain
@Autonomous(name = "AutoDriveTest")
public class AutoDriveTest extends LinearOpMode {

    private enum PathMode {
        BLUE_AUTO_2("BlueAuto2", BlueAuto2.START_POSE),
        BLUE_AUTO("BlueAuto", BlueAuto.START_POSE),
        RED_AUTO_2("RedAuto2", RedAuto2.START_POSE),
        RED_AUTO("RedAuto", RedAuto.START_POSE);

        final String label;
        final Pose2d startPose;

        PathMode(String label, Pose2d startPose) {
            this.label = label;
            this.startPose = startPose;
        }
    }

    private MecanumDrive drive;
    private volatile boolean stationaryWait = false;
    private volatile String currentStep = "INIT";

    @Override
    public void runOpMode() {
        PathMode selectedMode = PathMode.BLUE_AUTO_2;
        drive = new MecanumDrive(hardwareMap, selectedMode.startPose);

        // Allow selecting which Auto path to test while waiting for Start
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_up) {
                selectedMode = PathMode.BLUE_AUTO_2;
            } else if (gamepad1.dpad_down) {
                selectedMode = PathMode.BLUE_AUTO;
            } else if (gamepad1.dpad_right) {
                selectedMode = PathMode.RED_AUTO_2;
            } else if (gamepad1.dpad_left) {
                selectedMode = PathMode.RED_AUTO;
            }

            telemetry.addData("Status", "Ready (Drivetrain-Only Path Test)");
            telemetry.addData("Selected Path", selectedMode.label);
            telemetry.addData("Start Pose", selectedMode.startPose);
            telemetry.addLine("Select on gamepad1: UP=BlueAuto2 | DOWN=BlueAuto | RIGHT=RedAuto2 | LEFT=RedAuto");
            telemetry.update();
        }

        if (isStopRequested()) {
            stopDrive();
            return;
        }

        // Sync localizer to the selected path's start pose and build the drive-only trajectory
        drive.localizer.setPose(selectedMode.startPose);
        Action driveAction = buildDriveAction(selectedMode);
        FtcDashboard dashboard = FtcDashboard.getInstance();
        ElapsedTime runTimer = new ElapsedTime();

        while (opModeIsActive() && !isStopRequested()) {
            TelemetryPacket packet = new TelemetryPacket();

            boolean running = driveAction.run(packet);

            // Refresh odometry during stationary waits (when FollowTrajectoryAction is not running)
            if (stationaryWait) {
                drive.updatePoseEstimate();
            }

            Pose2d currentPose = drive.localizer.getPose();

            packet.put("Path", selectedMode.label);
            packet.put("Step", currentStep);
            packet.put("ElapsedSec", runTimer.seconds());
            dashboard.sendTelemetryPacket(packet);

            telemetry.addData("Path", selectedMode.label);
            telemetry.addData("Step", currentStep);
            telemetry.addData("Elapsed (s)", "%.2f", runTimer.seconds());
            telemetry.addData("Pose", "(%.1f, %.1f, %.1f deg)",
                    currentPose.position.x,
                    currentPose.position.y,
                    Math.toDegrees(currentPose.heading.toDouble()));
            telemetry.update();

            if (!running) {
                break;
            }
        }

        stopDrive();
    }

    private Action buildDriveAction(PathMode mode) {
        switch (mode) {
            case BLUE_AUTO:
                return buildBlueAutoPath();
            case RED_AUTO:
                return buildRedAutoPath();
            case RED_AUTO_2:
                return buildRedAuto2Path();
            case BLUE_AUTO_2:
            default:
                return buildBlueAuto2Path();
        }
    }

    private Action buildBlueAutoPath() {
        VelConstraint flowerIntakeVel = new TranslationalVelConstraint(BlueAuto.FLOWER_INTAKE_MAX_VEL_IN_PER_SEC);

        return drive.actionBuilder(BlueAuto.START_POSE)
                .stopAndAdd(() -> {
                    currentStep = "1. Wait (preload spin-up & shoot)";
                    stationaryWait = true;
                })
                .waitSeconds(BlueAuto.PRELOAD_SPINUP_SEC + BlueAuto.PRELOAD_SHOOT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "2. Driving UNDER Blue Hive to Flower 1";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(BlueAuto.STRAFE_RIGHT_POS)
                .strafeToConstantHeading(BlueAuto.UNDER_HIVE_EXIT_POS)
                .strafeToConstantHeading(BlueAuto.FLOWER1_APPROACH_POS)
                .stopAndAdd(() -> {
                    currentStep = "2. Wait (flower intake deploy)";
                    stationaryWait = true;
                })
                .waitSeconds(BlueAuto.FLOWER_INTAKE_DEPLOY_SEC)
                .stopAndAdd(() -> {
                    currentStep = "2. Driving into Flower 1";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(BlueAuto.FLOWER1_INTAKE_POS, flowerIntakeVel)
                .stopAndAdd(() -> {
                    currentStep = "2. Wait (Flower 1 intake & shoot)";
                    stationaryWait = true;
                })
                .waitSeconds(BlueAuto.FLOWER1_INTAKE_SHOOT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "3. Driving to Blue Wall Flower (Flower 2)";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(BlueAuto.FLOWER1_APPROACH_POS)
                .strafeToConstantHeading(BlueAuto.CLEAR_HIVE_RETURN_POS)
                .strafeToLinearHeading(BlueAuto.FLOWER2_APPROACH_POS, Math.toRadians(90.0))
                .strafeToConstantHeading(BlueAuto.FLOWER2_INTAKE_POS, flowerIntakeVel)
                .stopAndAdd(() -> {
                    currentStep = "3. Wait (Flower 2 intake & store)";
                    stationaryWait = true;
                })
                .waitSeconds(BlueAuto.FLOWER2_INTAKE_STORE_SEC)
                .stopAndAdd(() -> {
                    currentStep = "4. Backing off Flower 2";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(BlueAuto.FLOWER2_BACKOUT_POS)
                .stopAndAdd(() -> {
                    currentStep = "4. Wait (retract intake)";
                    stationaryWait = true;
                })
                .waitSeconds(BlueAuto.FLOWER_INTAKE_RETRACT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "4. Parking in Blue Loading Zone";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(BlueAuto.BLUE_PARK_POS)
                .stopAndAdd(() -> {
                    currentStep = "DONE - BlueAuto Drive Complete";
                    stationaryWait = true;
                })
                .build();
    }

    private Action buildBlueAuto2Path() {
        VelConstraint flowerIntakeVel = new TranslationalVelConstraint(BlueAuto2.FLOWER_INTAKE_MAX_VEL_IN_PER_SEC);

        return drive.actionBuilder(BlueAuto2.START_POSE)
                .stopAndAdd(() -> {
                    currentStep = "1. Wait (preload spin-up & shoot)";
                    stationaryWait = true;
                })
                .waitSeconds(BlueAuto2.PRELOAD_SPINUP_SEC + BlueAuto2.PRELOAD_SHOOT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "2. Driving UNDER Blue Hive to Flower 1";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(BlueAuto2.STRAFE_RIGHT_POS)
                .strafeToConstantHeading(BlueAuto2.UNDER_HIVE_EXIT_POS)
                .strafeToConstantHeading(BlueAuto2.FLOWER1_APPROACH_POS)
                .stopAndAdd(() -> {
                    currentStep = "2. Wait (flower intake deploy)";
                    stationaryWait = true;
                })
                .waitSeconds(BlueAuto2.FLOWER_INTAKE_DEPLOY_SEC)
                .stopAndAdd(() -> {
                    currentStep = "2. Driving into Flower 1";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(BlueAuto2.FLOWER1_INTAKE_POS, flowerIntakeVel)
                .stopAndAdd(() -> {
                    currentStep = "2. Wait (Flower 1 intake & shoot)";
                    stationaryWait = true;
                })
                .waitSeconds(BlueAuto2.FLOWER1_INTAKE_SHOOT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "3. Driving to Blue Wall Flower (Flower 2)";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(BlueAuto2.FLOWER1_APPROACH_POS)
                .strafeToConstantHeading(BlueAuto2.CLEAR_HIVE_RETURN_POS)
                .strafeToLinearHeading(BlueAuto2.FLOWER2_APPROACH_POS, Math.toRadians(90.0))
                .strafeToConstantHeading(BlueAuto2.FLOWER2_INTAKE_POS, flowerIntakeVel)
                .stopAndAdd(() -> {
                    currentStep = "3. Wait (Flower 2 intake & store)";
                    stationaryWait = true;
                })
                .waitSeconds(BlueAuto2.FLOWER2_INTAKE_STORE_SEC)
                .stopAndAdd(() -> {
                    currentStep = "4. Driving to opposite side of Blue Hive";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(BlueAuto2.FLOWER2_BACKOUT_POS)
                .strafeToLinearHeading(BlueAuto2.CLEAR_HIVE_RETURN_POS, Math.toRadians(180.0))
                .strafeToConstantHeading(BlueAuto2.FLOWER2_SHOOT_POS)
                .stopAndAdd(() -> {
                    currentStep = "4. Wait (Flower 2 shoot to tip Blue Hive)";
                    stationaryWait = true;
                })
                .waitSeconds(BlueAuto2.FLOWER2_SHOOT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "5. Parking in Blue Loading Zone";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(BlueAuto2.BLUE_PARK_POS)
                .stopAndAdd(() -> {
                    currentStep = "DONE - BlueAuto2 Drive Complete";
                    stationaryWait = true;
                })
                .build();
    }

    private Action buildRedAutoPath() {
        VelConstraint flowerIntakeVel = new TranslationalVelConstraint(RedAuto.FLOWER_INTAKE_MAX_VEL_IN_PER_SEC);

        return drive.actionBuilder(RedAuto.START_POSE)
                .stopAndAdd(() -> {
                    currentStep = "1. Wait (preload spin-up & shoot)";
                    stationaryWait = true;
                })
                .waitSeconds(RedAuto.PRELOAD_SPINUP_SEC + RedAuto.PRELOAD_SHOOT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "2. Driving UNDER Red Hive to Flower 1";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(RedAuto.STRAFE_LEFT_POS)
                .strafeToConstantHeading(RedAuto.UNDER_HIVE_EXIT_POS)
                .strafeToConstantHeading(RedAuto.FLOWER1_APPROACH_POS)
                .stopAndAdd(() -> {
                    currentStep = "2. Wait (flower intake deploy)";
                    stationaryWait = true;
                })
                .waitSeconds(RedAuto.FLOWER_INTAKE_DEPLOY_SEC)
                .stopAndAdd(() -> {
                    currentStep = "2. Driving into Flower 1";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(RedAuto.FLOWER1_INTAKE_POS, flowerIntakeVel)
                .stopAndAdd(() -> {
                    currentStep = "2. Wait (Flower 1 intake & shoot)";
                    stationaryWait = true;
                })
                .waitSeconds(RedAuto.FLOWER1_INTAKE_SHOOT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "3. Driving to Red Wall Flower (Flower 2)";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(RedAuto.FLOWER1_APPROACH_POS)
                .strafeToConstantHeading(RedAuto.CLEAR_HIVE_RETURN_POS)
                .strafeToLinearHeading(RedAuto.FLOWER2_APPROACH_POS, Math.toRadians(-90.0))
                .strafeToConstantHeading(RedAuto.FLOWER2_INTAKE_POS, flowerIntakeVel)
                .stopAndAdd(() -> {
                    currentStep = "3. Wait (Flower 2 intake & store)";
                    stationaryWait = true;
                })
                .waitSeconds(RedAuto.FLOWER2_INTAKE_STORE_SEC)
                .stopAndAdd(() -> {
                    currentStep = "4. Backing off Flower 2";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(RedAuto.FLOWER2_BACKOUT_POS)
                .stopAndAdd(() -> {
                    currentStep = "4. Wait (retract intake)";
                    stationaryWait = true;
                })
                .waitSeconds(RedAuto.FLOWER_INTAKE_RETRACT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "4. Parking in Red Loading Zone";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(RedAuto.RED_PARK_POS)
                .stopAndAdd(() -> {
                    currentStep = "DONE - RedAuto Drive Complete";
                    stationaryWait = true;
                })
                .build();
    }

    private Action buildRedAuto2Path() {
        VelConstraint flowerIntakeVel = new TranslationalVelConstraint(RedAuto2.FLOWER_INTAKE_MAX_VEL_IN_PER_SEC);

        return drive.actionBuilder(RedAuto2.START_POSE)
                .stopAndAdd(() -> {
                    currentStep = "1. Wait (preload spin-up & shoot)";
                    stationaryWait = true;
                })
                .waitSeconds(RedAuto2.PRELOAD_SPINUP_SEC + RedAuto2.PRELOAD_SHOOT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "2. Driving UNDER Red Hive to Flower 1";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(RedAuto2.STRAFE_LEFT_POS)
                .strafeToConstantHeading(RedAuto2.UNDER_HIVE_EXIT_POS)
                .strafeToConstantHeading(RedAuto2.FLOWER1_APPROACH_POS)
                .stopAndAdd(() -> {
                    currentStep = "2. Wait (flower intake deploy)";
                    stationaryWait = true;
                })
                .waitSeconds(RedAuto2.FLOWER_INTAKE_DEPLOY_SEC)
                .stopAndAdd(() -> {
                    currentStep = "2. Driving into Flower 1";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(RedAuto2.FLOWER1_INTAKE_POS, flowerIntakeVel)
                .stopAndAdd(() -> {
                    currentStep = "2. Wait (Flower 1 intake & shoot)";
                    stationaryWait = true;
                })
                .waitSeconds(RedAuto2.FLOWER1_INTAKE_SHOOT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "3. Driving to Red Wall Flower (Flower 2)";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(RedAuto2.FLOWER1_APPROACH_POS)
                .strafeToConstantHeading(RedAuto2.CLEAR_HIVE_RETURN_POS)
                .strafeToLinearHeading(RedAuto2.FLOWER2_APPROACH_POS, Math.toRadians(-90.0))
                .strafeToConstantHeading(RedAuto2.FLOWER2_INTAKE_POS, flowerIntakeVel)
                .stopAndAdd(() -> {
                    currentStep = "3. Wait (Flower 2 intake & store)";
                    stationaryWait = true;
                })
                .waitSeconds(RedAuto2.FLOWER2_INTAKE_STORE_SEC)
                .stopAndAdd(() -> {
                    currentStep = "4. Driving to opposite side of Red Hive";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(RedAuto2.FLOWER2_BACKOUT_POS)
                .strafeToLinearHeading(RedAuto2.CLEAR_HIVE_RETURN_POS, Math.toRadians(180.0))
                .strafeToConstantHeading(RedAuto2.FLOWER2_SHOOT_POS)
                .stopAndAdd(() -> {
                    currentStep = "4. Wait (Flower 2 shoot to tip Red Hive)";
                    stationaryWait = true;
                })
                .waitSeconds(RedAuto2.FLOWER2_SHOOT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "5. Parking in Red Loading Zone";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(RedAuto2.RED_PARK_POS)
                .stopAndAdd(() -> {
                    currentStep = "DONE - RedAuto2 Drive Complete";
                    stationaryWait = true;
                })
                .build();
    }

    private void stopDrive() {
        if (drive != null) {
            drive.leftFront.setPower(0.0);
            drive.leftBack.setPower(0.0);
            drive.rightBack.setPower(0.0);
            drive.rightFront.setPower(0.0);
        }
    }
}
