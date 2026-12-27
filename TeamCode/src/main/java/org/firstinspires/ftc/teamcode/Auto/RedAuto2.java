package org.firstinspires.ftc.teamcode.Auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "RedAuto2")
public class RedAuto2 extends LinearOpMode {
    // =========================================================================
    // 2026-27 BIOBUZZ Field Coordinates (Road Runner / MeepMeep frame: Red half is y < 0)
    // Variant of RedAuto (mirrors BlueAuto2 across y = 0): after intaking Flower 2,
    // drives to the opposite side of the Red Hive (+X / Audience side) to shoot the
    // 4 stored pollen and tip the Hive, then parks in the Red Loading Zone.
    // =========================================================================

    // Starts flush on Rear Wall (x = -72) directly in front of the Red Hive (0, -14), facing +X
    public static final Pose2d START_POSE = new Pose2d(-63.0, -14.0, Math.toRadians(0.0));

    // Hive targets: Red Alliance scores in Red Hive (0, -14).
    @SuppressWarnings("unused")
    public static final Pose2d BLUE_HIVE_TARGET = new Pose2d(0.0, 14.0, 0.0);
    public static final Pose2d RED_HIVE_TARGET = new Pose2d(0.0, -14.0, 0.0);
    public static final Pose2d HIVE_TARGET = RED_HIVE_TARGET;

    // Waypoints for an 18"x18" robot (<= 29" tall to clear 30.6" Hive underside):
    // A-frame foot bars sit at y = +/-24.73 (x in [-19.5, +19.5]); tunnel runs open along X.
    // At y = -11.5, robot spans y in [-20.5, -2.5]: clears Red A-frame leg AND stays on Red half (y < 0).
    public static final Vector2d STRAFE_LEFT_POS = new Vector2d(-63.0, -11.5);
    public static final Vector2d UNDER_HIVE_EXIT_POS = new Vector2d(36.0, -11.5);
    public static final Vector2d FLOWER1_APPROACH_POS = new Vector2d(44.0, -24.0);
    public static final Vector2d FLOWER1_INTAKE_POS = new Vector2d(59.0, -24.0); // Audience Wall Flower (+72, -24)
    public static final Vector2d CLEAR_HIVE_RETURN_POS = new Vector2d(44.0, -44.0);
    public static final Vector2d FLOWER2_APPROACH_POS = new Vector2d(-24.0, -46.0);
    public static final Vector2d FLOWER2_INTAKE_POS = new Vector2d(-24.0, -59.0); // Red Wall Flower (-24, -72)
    public static final Vector2d FLOWER2_BACKOUT_POS = new Vector2d(-24.0, -50.0);
    // Opposite side of the Red Hive from START_POSE (-63, -14) so shots hit the tipping side
    public static final Vector2d FLOWER2_SHOOT_POS = new Vector2d(59.0, -14.0);
    // Parks inside Red Loading Zone (x in [24, 48], y <= -61) while staying 6" off y = -72 wall (LEAVE + PARK)
    public static final Vector2d RED_PARK_POS = new Vector2d(36.0, -57.0);

    // Slower translational speed when driving into flowers so balls intake cleanly without bouncing
    public static final double FLOWER_INTAKE_MAX_VEL_IN_PER_SEC = 22.0;

    // =========================================================================
    // Realistic Timing Budget (seconds — accounts for flywheel spin-up, 3 volleys
    // of 4 balls to tip the Hive, servo travel, and park; targets ~27-28s < 30s limit)
    // =========================================================================
    public static final double PRELOAD_SPINUP_SEC = 1.0;        // Flywheel spin-up from rest
    public static final double PRELOAD_SHOOT_SEC = 2.4;         // Shoot all 4 pre-loaded pollen
    public static final double FLOWER_INTAKE_DEPLOY_SEC = 0.6;  // Flower intake servo drop + turret slew settle
    public static final double FLOWER1_INTAKE_SHOOT_SEC = 3.0;  // Intake all 4 balls from Flower 1 & shoot
    public static final double FLOWER2_INTAKE_STORE_SEC = 1.8;  // Intake & store all 4 balls from Flower 2
    public static final double FLOWER2_SHOOT_SEC = 2.4;         // Shoot all 4 Flower 2 balls to tip the Hive

    // =========================================================================
    // Servo & Motor Capabilities (Axon MINI turret, Axon MAX MK2 hood, Shooter DcMotorEx)
    // =========================================================================
    private static final double AXON_PWM_LOWER_US = 500.0;
    private static final double AXON_PWM_UPPER_US = 2500.0;
    private static final double AXON_RANGE_DEGREES = 360.0;

    // Axon MINI turret limits: safe stop margins (avoids hard end-stops at 0.0 / 1.0)
    // and physical slew rate (~300 deg/s under turret inertia; no-load ~545 deg/s)
    private static final double TURRET_CENTER_POS = 0.5;
    private static final double TURRET_MIN_POS = 0.02; // -172.8 deg
    private static final double TURRET_MAX_POS = 0.98; // +172.8 deg
    private static final double TURRET_MAX_DEG_PER_SEC = 300.0;
    private static final double TURRET_ALIGN_TOLERANCE_DEG = 6.0;
    // Hold turret angle while passing directly under Hive center (< 8") to prevent singularity thrashing
    private static final double MIN_TURRET_TRACK_DIST_IN = 8.0;

    // Shooter flywheel settings (matches FlywheelTest & RedTeleop)
    private static final double SHOOTER_POWER = 0.5;
    private static final double SHOOTER_SPINUP_SEC = 0.8; // Wait for flywheel to reach speed before kicking

    // Mechanism positions & motor polarities (matches RedTeleop)
    private static final double FLOWER_INTAKE_UP = 0.0;
    private static final double FLOWER_INTAKE_DOWN = 0.4;
    private static final double COMPRESSION_HOOD_POLLEN_POS = 0.0;
    private static final double INTAKE_IN_POWER = -1.0;
    private static final double TRANSFER_FEED_POWER = -1.0;
    private static final double KICKER_FEED_POWER = -1.0;

    private MecanumDrive drive;
    private DcMotor intakeMotor;
    private DcMotorEx shooterMotor;
    private DcMotor transferMotor;
    private DcMotor kicker;
    private Servo intakeServo1;
    private Servo intakeServo2;
    private Servo turret;

    // Live mechanism state flags updated by Road Runner actions and applied every control loop
    private volatile boolean shooterActive = false;
    private volatile boolean intakeAndTransferActive = false;
    private volatile boolean kickerActive = false;
    private volatile boolean flowerIntakeLowered = false;
    private volatile boolean stationaryWait = false;
    private volatile String currentStep = "INIT";

    // Runtime tracking state for turret slew limiting & flywheel readiness
    private double currentTurretPos = TURRET_CENTER_POS;
    private double lastTargetTurretPos = TURRET_CENTER_POS;
    private double lastRelativeAngleDeg = 0.0;
    private double lastDistanceToHiveIn = 0.0;
    private boolean turretAligned = true;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime shooterActiveTimer = new ElapsedTime();
    private boolean wasShooterActive = false;

    @Override
    public void runOpMode() {
        initHardware();

        // Pre-aim turret immediately from START_POSE during init (compression hood stays fixed at 0.0)
        double initTargetPos = computeTargetTurretPos(START_POSE);
        currentTurretPos = initTargetPos;
        lastTargetTurretPos = initTargetPos;
        turret.setPosition(currentTurretPos);

        Action autoAction = buildAutoAction();
        FtcDashboard dashboard = FtcDashboard.getInstance();

        telemetry.addData("Status", "Ready (RedAuto2 - Tip Hive with Flower 2 & Park)");
        telemetry.addData("Start Pose", START_POSE);
        telemetry.addData("Hive Target", HIVE_TARGET);
        telemetry.addData("Init Turret Angle", "%.1f deg (pos %.3f)", lastRelativeAngleDeg, currentTurretPos);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            stopAllHardware();
            return;
        }

        loopTimer.reset();
        shooterActiveTimer.reset();

        boolean running = true;
        while (opModeIsActive() && !isStopRequested() && running) {
            double dtSeconds = Math.max(loopTimer.seconds(), 1e-3);
            loopTimer.reset();

            TelemetryPacket packet = new TelemetryPacket();

            // Step Road Runner trajectory & scheduled mechanism events
            running = autoAction.run(packet);

            // During stationary waitSeconds(), FollowTrajectoryAction isn't running, so refresh odometry here
            if (stationaryWait) {
                drive.updatePoseEstimate();
            }

            // Read live Road Runner coordinates and compute + slew turret aim toward the Hive
            Pose2d currentPose = drive.localizer.getPose();
            updateTurretTracking(currentPose, dtSeconds);

            // Run shooter flywheel (matches FlywheelTest) and check spin-up readiness before kicking
            double shooterPower = updateShooterFlywheel();
            double currentVelocity = shooterMotor.getVelocity();
            boolean flywheelReady = isFlywheelReady();

            // Apply intake+transfer, kicker (gated by turret aim + flywheel speed), and flower intake servos
            applyMechanismOutputs(flywheelReady);

            // Stream telemetry to FTC Dashboard & Driver Station
            packet.put("Step", currentStep);
            packet.put("DistanceToHiveIn", lastDistanceToHiveIn);
            packet.put("TurretTargetDeg", lastRelativeAngleDeg);
            packet.put("TurretServoPos", currentTurretPos);
            packet.put("TurretAligned", turretAligned);
            packet.put("ShooterPower", shooterPower);
            packet.put("ShooterVelocity", currentVelocity);
            packet.put("FlywheelReady", flywheelReady);
            dashboard.sendTelemetryPacket(packet);

            telemetry.addData("Step", currentStep);
            telemetry.addData("Pose", "(%.1f, %.1f, %.1f deg)",
                    currentPose.position.x,
                    currentPose.position.y,
                    Math.toDegrees(currentPose.heading.toDouble()));
            telemetry.addData("Hive Dist / Angle", "%.1f in / %.1f deg",
                    lastDistanceToHiveIn, lastRelativeAngleDeg);
            telemetry.addData("Turret Pos / Aligned", "%.3f / %s",
                    currentTurretPos, turretAligned ? "YES" : "SLEWING");
            telemetry.addData("Shooter Power / Vel", "%.2f / %.0f (%s)",
                    shooterPower, currentVelocity, flywheelReady ? "READY" : "SPINUP");
            telemetry.addData("Intake+Transfer / Kicker / Servos", "%s / %s / %.1f",
                    intakeAndTransferActive ? "ON" : "OFF",
                    kickerActive ? "ON" : "OFF",
                    flowerIntakeLowered ? FLOWER_INTAKE_DOWN : FLOWER_INTAKE_UP);
            telemetry.update();
        }

        stopAllHardware();
    }

    private Action buildAutoAction() {
        VelConstraint flowerIntakeVel = new TranslationalVelConstraint(FLOWER_INTAKE_MAX_VEL_IN_PER_SEC);

        return drive.actionBuilder(START_POSE)
                // =============================================================
                // STEP 1: Start directly in front of the Hive & shoot 4 pre-loaded Pollen
                // =============================================================
                .stopAndAdd(() -> {
                    currentStep = "1. Spinning up shooter in front of Hive";
                    shooterActive = true;
                    intakeAndTransferActive = false;
                    kickerActive = false;
                    flowerIntakeLowered = false;
                    stationaryWait = true;
                })
                .waitSeconds(PRELOAD_SPINUP_SEC)
                .stopAndAdd(() -> {
                    currentStep = "1. Shooting 4 pre-loaded pollen";
                    intakeAndTransferActive = true;
                    kickerActive = true;
                })
                .waitSeconds(PRELOAD_SHOOT_SEC)

                // =============================================================
                // STEP 2: Strafe left a little, drive STRAIGHT UNDER the Hive,
                // lower flower intake, drive into Audience Wall Flower & shoot all 4 balls
                // =============================================================
                .stopAndAdd(() -> {
                    currentStep = "2. Strafing left & driving UNDER Hive";
                    stationaryWait = false;
                    intakeAndTransferActive = false;
                    kickerActive = false;
                    shooterActive = true; // Keep flywheel spun up while crossing under Hive
                })
                .strafeToConstantHeading(STRAFE_LEFT_POS)
                .strafeToConstantHeading(UNDER_HIVE_EXIT_POS)
                .strafeToConstantHeading(FLOWER1_APPROACH_POS)

                // Lower flower intake & start intake + transfer + kicker + shooter BEFORE reaching Flower 1
                .stopAndAdd(() -> {
                    currentStep = "2. Lowering flower intake & aligning turret";
                    stationaryWait = true;
                    flowerIntakeLowered = true;
                    intakeAndTransferActive = true;
                    kickerActive = true;
                    shooterActive = true;
                })
                .waitSeconds(FLOWER_INTAKE_DEPLOY_SEC)
                .stopAndAdd(() -> {
                    currentStep = "2. Driving into Flower 1 & shooting immediately";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(FLOWER1_INTAKE_POS, flowerIntakeVel)
                .stopAndAdd(() -> {
                    currentStep = "2. Intaking & shooting all 4 Flower 1 pollen";
                    stationaryWait = true;
                })
                .waitSeconds(FLOWER1_INTAKE_SHOOT_SEC)

                // =============================================================
                // STEP 3: Drive to Red Wall Flower (Flower 2) with intake ALREADY lowered;
                // intake + transfer stage all 4 balls in the kicker area (NO kicker / shooter)
                // =============================================================
                .stopAndAdd(() -> {
                    currentStep = "3. Moving to Red Wall Flower (store only)";
                    stationaryWait = false;
                    kickerActive = false;
                    shooterActive = false;
                    flowerIntakeLowered = true;
                    intakeAndTransferActive = true;
                })
                .strafeToConstantHeading(FLOWER1_APPROACH_POS)
                .strafeToConstantHeading(CLEAR_HIVE_RETURN_POS)
                .strafeToLinearHeading(FLOWER2_APPROACH_POS, Math.toRadians(-90.0))
                .stopAndAdd(() -> currentStep = "3. Driving into Red Wall Flower (store only)")
                .strafeToConstantHeading(FLOWER2_INTAKE_POS, flowerIntakeVel)
                .stopAndAdd(() -> {
                    currentStep = "3. Intaking & storing 4 Flower 2 pollen";
                    stationaryWait = true;
                })
                .waitSeconds(FLOWER2_INTAKE_STORE_SEC)

                // =============================================================
                // STEP 4: Back off Flower 2, retract intake, pre-spin flywheel while
                // driving to the opposite (+X) side of the Hive, and shoot 4 balls to tip it
                // =============================================================
                .stopAndAdd(() -> {
                    currentStep = "4. Driving to opposite side of Hive & spinning up";
                    stationaryWait = false;
                    intakeAndTransferActive = false;
                    kickerActive = false;
                    flowerIntakeLowered = false;
                    shooterActive = true; // Pre-spin flywheel during drive so it's ready on arrival
                })
                .strafeToConstantHeading(FLOWER2_BACKOUT_POS)
                .strafeToLinearHeading(CLEAR_HIVE_RETURN_POS, Math.toRadians(180.0))
                .strafeToConstantHeading(FLOWER2_SHOOT_POS)
                .stopAndAdd(() -> {
                    currentStep = "4. Shooting 4 Flower 2 pollen to tip Red Hive";
                    stationaryWait = true;
                    intakeAndTransferActive = true;
                    kickerActive = true;
                    shooterActive = true;
                })
                .waitSeconds(FLOWER2_SHOOT_SEC)

                // =============================================================
                // STEP 5: Stop mechanisms and park in the Red Loading Zone
                // (stays at x >= 36, completely clear of the Hive A-frame; scores LEAVE + PARK)
                // =============================================================
                .stopAndAdd(() -> {
                    currentStep = "5. Parking in Red Loading Zone";
                    stationaryWait = false;
                    intakeAndTransferActive = false;
                    kickerActive = false;
                    shooterActive = false;
                })
                .strafeToConstantHeading(RED_PARK_POS)
                .stopAndAdd(() -> {
                    currentStep = "DONE - Hive Tipped & Parked";
                    stationaryWait = true;
                })
                .build();
    }

    private void initHardware() {
        drive = new MecanumDrive(hardwareMap, START_POSE);

        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "Shooter");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        kicker = hardwareMap.get(DcMotor.class, "kicker");

        intakeServo1 = hardwareMap.get(Servo.class, "intakeServo1");
        intakeServo2 = hardwareMap.get(Servo.class, "intakeServo2");
        Servo compressionHood1 = hardwareMap.get(Servo.class, "compressionhood1");
        Servo compressionHood2 = hardwareMap.get(Servo.class, "compressionhood2");
        turret = hardwareMap.get(Servo.class, "turret");

        // Match RedTeleop motor directions & electrical protections
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        transferMotor.setDirection(DcMotor.Direction.FORWARD);

        // Match FlywheelTest / RedTeleop shooter motor configuration
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setCurrentAlert(8.0, CurrentUnit.AMPS);

        // Configure Axon servos for full 500-2500 us PWM range (~360 deg positional travel)
        configureAxonPwmRange(compressionHood1);
        configureAxonPwmRange(compressionHood2);
        configureAxonPwmRange(turret);

        // Compression hood servos face each other -> opposite shaft directions; hold at 0.0 (primed for pollen)
        compressionHood1.setDirection(Servo.Direction.FORWARD);
        compressionHood2.setDirection(Servo.Direction.REVERSE);
        compressionHood1.setPosition(COMPRESSION_HOOD_POLLEN_POS);
        compressionHood2.setPosition(COMPRESSION_HOOD_POLLEN_POS);

        intakeServo1.setPosition(FLOWER_INTAKE_UP);
        intakeServo2.setPosition(FLOWER_INTAKE_UP);
        turret.setPosition(TURRET_CENTER_POS);
    }

    /**
     * Computes target turret servo position [TURRET_MIN_POS, TURRET_MAX_POS] from Road Runner pose.
     * Uses atan2(targetY - robotY, targetX - robotX) minus robot heading, normalized to [-180, +180] deg.
     */
    private double computeTargetTurretPos(Pose2d currentPose) {
        double deltaX = HIVE_TARGET.position.x - currentPose.position.x;
        double deltaY = HIVE_TARGET.position.y - currentPose.position.y;
        lastDistanceToHiveIn = Math.hypot(deltaX, deltaY);

        // Guard against angle singularity when driving directly underneath the Hive center
        if (lastDistanceToHiveIn < MIN_TURRET_TRACK_DIST_IN) {
            return lastTargetTurretPos;
        }

        double fieldAngleDeg = Math.toDegrees(Math.atan2(deltaY, deltaX));
        double robotHeadingDeg = Math.toDegrees(currentPose.heading.toDouble());
        lastRelativeAngleDeg = AngleUnit.normalizeDegrees(fieldAngleDeg - robotHeadingDeg);

        double rawServoPos = TURRET_CENTER_POS + (lastRelativeAngleDeg / AXON_RANGE_DEGREES);
        return Range.clip(rawServoPos, TURRET_MIN_POS, TURRET_MAX_POS);
    }

    /**
     * Continuously tracks the Hive while respecting the Axon MINI's physical slew rate & hard-stop limits.
     */
    private void updateTurretTracking(Pose2d currentPose, double dtSeconds) {
        double targetPos = computeTargetTurretPos(currentPose);
        lastTargetTurretPos = targetPos;

        double maxStep = (TURRET_MAX_DEG_PER_SEC / AXON_RANGE_DEGREES) * dtSeconds;
        double error = targetPos - currentTurretPos;

        if (Math.abs(error) <= maxStep) {
            currentTurretPos = targetPos;
        } else {
            currentTurretPos += Math.signum(error) * maxStep;
        }
        currentTurretPos = Range.clip(currentTurretPos, TURRET_MIN_POS, TURRET_MAX_POS);
        turret.setPosition(currentTurretPos);

        double remainingDeg = Math.abs(targetPos - currentTurretPos) * AXON_RANGE_DEGREES;
        turretAligned = remainingDeg <= TURRET_ALIGN_TOLERANCE_DEG;
    }

    private double updateShooterFlywheel() {
        if (shooterActive && !wasShooterActive) {
            shooterActiveTimer.reset();
        }
        wasShooterActive = shooterActive;
        double shooterPower = shooterActive ? SHOOTER_POWER : 0.0;
        shooterMotor.setPower(shooterPower);
        return shooterPower;
    }

    /**
     * Verifies the flywheel has finished spinning up to speed before kicking balls.
     */
    private boolean isFlywheelReady() {
        return shooterActive && shooterActiveTimer.seconds() >= SHOOTER_SPINUP_SEC;
    }

    private void applyMechanismOutputs(boolean flywheelReady) {
        // Intake and transfer run together to pull balls in and stage them in the kicker area
        intakeMotor.setPower(intakeAndTransferActive ? INTAKE_IN_POWER : 0.0);
        transferMotor.setPower(intakeAndTransferActive ? TRANSFER_FEED_POWER : 0.0);

        // Kicker runs with the shooter to launch staged balls up into the flywheel (gated by aim & speed)
        boolean readyToLaunch = shooterActive && kickerActive && turretAligned && flywheelReady;
        kicker.setPower(readyToLaunch ? KICKER_FEED_POWER : 0.0);

        double intakeServoPos = flowerIntakeLowered ? FLOWER_INTAKE_DOWN : FLOWER_INTAKE_UP;
        intakeServo1.setPosition(intakeServoPos);
        intakeServo2.setPosition(intakeServoPos);
    }

    private void stopAllHardware() {
        shooterActive = false;
        intakeAndTransferActive = false;
        kickerActive = false;

        if (drive != null) {
            drive.leftFront.setPower(0.0);
            drive.leftBack.setPower(0.0);
            drive.rightBack.setPower(0.0);
            drive.rightFront.setPower(0.0);
        }
        if (shooterMotor != null) {
            shooterMotor.setPower(0.0);
        }
        if (intakeMotor != null) {
            intakeMotor.setPower(0.0);
        }
        if (transferMotor != null) {
            transferMotor.setPower(0.0);
        }
        if (kicker != null) {
            kicker.setPower(0.0);
        }
    }

    private static void configureAxonPwmRange(Servo servo) {
        if (servo instanceof PwmControl) {
            PwmControl pwmControl = (PwmControl) servo;
            pwmControl.setPwmRange(new PwmControl.PwmRange(AXON_PWM_LOWER_US, AXON_PWM_UPPER_US));
            pwmControl.setPwmEnable();
        }
    }
}
