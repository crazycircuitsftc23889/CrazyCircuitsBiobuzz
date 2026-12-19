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
import org.firstinspires.ftc.teamcode.Teleop.PIDController;

@Autonomous(name = "BlueAuto")
public class BlueAuto extends LinearOpMode {
    // =========================================================================
    // 2026-27 BIOBUZZ Field Coordinates (Road Runner / MeepMeep frame: Blue half is y > 0)
    // Keep START_POSE, waypoints, constraints, and timings in sync with MeepMeepTesting.java.
    // =========================================================================

    // Starts flush on Rear Wall (x = -72) directly in front of the Blue Hive (0, +14), facing +X
    public static final Pose2d START_POSE = new Pose2d(-63.0, 14.0, Math.toRadians(0.0));

    // Hive targets: Blue Alliance scores in Blue Hive (0, +14).
    // Swap HIVE_TARGET to RED_HIVE_TARGET only if you intentionally want to aim at the Red Hive.
    public static final Pose2d BLUE_HIVE_TARGET = new Pose2d(0.0, 14.0, 0.0);
    @SuppressWarnings("unused")
    public static final Pose2d RED_HIVE_TARGET = new Pose2d(0.0, -14.0, 0.0);
    public static final Pose2d HIVE_TARGET = BLUE_HIVE_TARGET;

    // Waypoints for an 18"x18" robot (<= 29" tall to clear 30.6" Hive underside):
    // A-frame foot bars sit at y = +/-24.73 (x in [-19.5, +19.5]); tunnel runs open along X.
    // At y = 11.5, robot spans y in [2.5, 20.5]: clears Blue A-frame leg AND stays on Blue half (y > 0).
    public static final Vector2d STRAFE_RIGHT_POS = new Vector2d(-63.0, 11.5);
    public static final Vector2d UNDER_HIVE_EXIT_POS = new Vector2d(36.0, 11.5);
    public static final Vector2d FLOWER1_APPROACH_POS = new Vector2d(44.0, 24.0);
    public static final Vector2d FLOWER1_INTAKE_POS = new Vector2d(59.0, 24.0); // Audience Wall Flower (+72, +24)
    public static final Vector2d CLEAR_HIVE_RETURN_POS = new Vector2d(44.0, 44.0);
    public static final Vector2d FLOWER2_APPROACH_POS = new Vector2d(-24.0, 46.0);
    public static final Vector2d FLOWER2_INTAKE_POS = new Vector2d(-24.0, 59.0); // Blue Wall Flower (-24, +72)
    public static final Vector2d FLOWER2_BACKOUT_POS = new Vector2d(-24.0, 50.0);
    // Parks inside Blue Loading Zone (x in [24, 48], y >= 61) while staying 6" off y = 72 wall (LEAVE + PARK)
    public static final Vector2d BLUE_PARK_POS = new Vector2d(36.0, 57.0);

    // Slower translational speed when driving into flowers so balls intake cleanly without bouncing
    public static final double FLOWER_INTAKE_MAX_VEL_IN_PER_SEC = 22.0;

    // =========================================================================
    // Realistic Timing Budget (seconds — accounts for flywheel spin-up, shot
    // recovery, servo travel, and 4-ball intake; total auto ~22-23s < 30s limit)
    // =========================================================================
    public static final double PRELOAD_SPINUP_SEC = 1.0;        // Flywheel spin-up from rest
    public static final double PRELOAD_SHOOT_SEC = 2.6;         // Shoot all 4 pre-loaded pollen + recovery
    public static final double FLOWER_INTAKE_DEPLOY_SEC = 0.6;  // Flower intake servo drop + turret slew settle
    public static final double FLOWER1_INTAKE_SHOOT_SEC = 3.2;  // Intake all 4 balls from Flower 1 & shoot
    public static final double FLOWER2_INTAKE_STORE_SEC = 2.0;  // Intake & store all 4 balls from Flower 2
    public static final double FLOWER_INTAKE_RETRACT_SEC = 0.3; // Retract flower intake before parking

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

    // Shooter flywheel feedforward + PID (matches BlueTeleop)
    private static final double SHOOTER_KF = 0.00042;
    private static final double SHOOTER_MAX_POWER = 0.9;
    private static final double SHOOTER_TARGET_VELOCITY = 1800.0; // ticks/sec; tune for ~60" shot distance
    private static final double SHOOTER_READY_MIN_VELOCITY = 1550.0; // Minimum flywheel speed before kicker feeds
    // Safety fallback if encoder isn't reporting ticks/sec during bench testing
    private static final double SHOOTER_ENCODER_FALLBACK_SEC = 1.2;

    // Mechanism positions & motor polarities (matches BlueTeleop)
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
    private PIDController shooterPid;

    // Live mechanism state flags updated by Road Runner actions and applied every control loop
    private volatile boolean shooterActive = false;
    private volatile boolean intakeActive = false;
    private volatile boolean feedAndKickActive = false;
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

        telemetry.addData("Status", "Ready (BlueAuto - Start in front of Hive, Drive Under)");
        telemetry.addData("Start Pose", START_POSE);
        telemetry.addData("Hive Target", HIVE_TARGET);
        telemetry.addData("Init Turret Angle", "%.1f deg (pos %.3f)", lastRelativeAngleDeg, currentTurretPos);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            stopAllHardware();
            return;
        }

        shooterPid.reset();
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

            // Run shooter flywheel feedforward + PID and check readiness before kicking
            double currentVelocity = shooterMotor.getVelocity();
            double shooterPower = updateShooterFlywheel(currentVelocity);
            boolean flywheelReady = isFlywheelReady(currentVelocity);

            // Apply intake, transfer, kicker (gated by turret aim + flywheel speed), and flower intake servos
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
            telemetry.addData("Intake / Feed / Servos", "%s / %s / %.1f",
                    intakeActive ? "ON" : "OFF",
                    feedAndKickActive ? "ON" : "OFF",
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
                    intakeActive = false;
                    feedAndKickActive = false;
                    flowerIntakeLowered = false;
                    stationaryWait = true;
                })
                .waitSeconds(PRELOAD_SPINUP_SEC)
                .stopAndAdd(() -> {
                    currentStep = "1. Shooting 4 pre-loaded pollen";
                    intakeActive = true;
                    feedAndKickActive = true;
                })
                .waitSeconds(PRELOAD_SHOOT_SEC)

                // =============================================================
                // STEP 2: Strafe right a little, drive STRAIGHT UNDER the Hive,
                // lower flower intake, drive into Audience Wall Flower & shoot all 4 balls
                // =============================================================
                .stopAndAdd(() -> {
                    currentStep = "2. Strafing right & driving UNDER Hive";
                    stationaryWait = false;
                    intakeActive = false;
                    feedAndKickActive = false;
                    shooterActive = true; // Keep flywheel spun up while crossing under Hive
                })
                .strafeToConstantHeading(STRAFE_RIGHT_POS)
                .strafeToConstantHeading(UNDER_HIVE_EXIT_POS)
                .strafeToConstantHeading(FLOWER1_APPROACH_POS)

                // Lower flower intake & start intake + transfer + kicker + shooter BEFORE reaching Flower 1
                .stopAndAdd(() -> {
                    currentStep = "2. Lowering flower intake & aligning turret";
                    stationaryWait = true;
                    flowerIntakeLowered = true;
                    intakeActive = true;
                    feedAndKickActive = true;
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
                // STEP 3: Drive to nearest remaining Blue Flower (Blue Wall Flower)
                // with intake ALREADY lowered; store balls (NO kicker / transfer / shooter)
                // =============================================================
                .stopAndAdd(() -> {
                    currentStep = "3. Moving to Blue Wall Flower (store only)";
                    stationaryWait = false;
                    feedAndKickActive = false;
                    shooterActive = false;
                    flowerIntakeLowered = true;
                    intakeActive = true;
                })
                .strafeToConstantHeading(FLOWER1_APPROACH_POS)
                .strafeToConstantHeading(CLEAR_HIVE_RETURN_POS)
                .strafeToLinearHeading(FLOWER2_APPROACH_POS, Math.toRadians(90.0))
                .stopAndAdd(() -> currentStep = "3. Driving into Blue Wall Flower (store only)")
                .strafeToConstantHeading(FLOWER2_INTAKE_POS, flowerIntakeVel)
                .stopAndAdd(() -> {
                    currentStep = "3. Intaking & storing 4 Flower 2 pollen";
                    stationaryWait = true;
                })
                .waitSeconds(FLOWER2_INTAKE_STORE_SEC)

                // =============================================================
                // STEP 4: Stop intake, back out, retract flower intake, and park
                // in the Blue Loading Zone (scores both LEAVE + AUTO PARK)
                // =============================================================
                .stopAndAdd(() -> {
                    currentStep = "4. Backing off Flower 2";
                    stationaryWait = false;
                    intakeActive = false;
                    feedAndKickActive = false;
                    shooterActive = false;
                })
                .strafeToConstantHeading(FLOWER2_BACKOUT_POS)
                .stopAndAdd(() -> {
                    currentStep = "4. Retracting flower intake";
                    stationaryWait = true;
                    flowerIntakeLowered = false;
                })
                .waitSeconds(FLOWER_INTAKE_RETRACT_SEC)
                .stopAndAdd(() -> {
                    currentStep = "4. Parking in Blue Loading Zone";
                    stationaryWait = false;
                })
                .strafeToConstantHeading(BLUE_PARK_POS)
                .stopAndAdd(() -> {
                    currentStep = "DONE - Parked (LEAVE + AUTO PARK)";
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

        // Match BlueTeleop motor directions & electrical protections
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        transferMotor.setDirection(DcMotor.Direction.FORWARD);

        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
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

        shooterPid = new PIDController(0.001, 0.0006, 0);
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

    private double updateShooterFlywheel(double currentVelocity) {
        double shooterPower = 0.0;
        if (shooterActive) {
            if (!wasShooterActive) {
                shooterActiveTimer.reset();
            }
            double feedforward = SHOOTER_TARGET_VELOCITY * SHOOTER_KF;
            double pidCorrection = shooterPid.calculate(currentVelocity, SHOOTER_TARGET_VELOCITY);
            shooterPower = Range.clip(feedforward + pidCorrection, 0.0, SHOOTER_MAX_POWER);
        } else {
            shooterPid.reset();
        }
        wasShooterActive = shooterActive;
        shooterMotor.setPower(shooterPower);
        return shooterPower;
    }

    /**
     * Verifies the flywheel has reached launch speed before kicking balls.
     * Includes a fallback timeout if encoder feedback is absent during dry-runs.
     */
    private boolean isFlywheelReady(double currentVelocity) {
        if (!shooterActive) {
            return false;
        }
        if (currentVelocity >= SHOOTER_READY_MIN_VELOCITY) {
            return true;
        }
        return shooterActiveTimer.seconds() >= SHOOTER_ENCODER_FALLBACK_SEC && Math.abs(currentVelocity) < 50.0;
    }

    private void applyMechanismOutputs(boolean flywheelReady) {
        intakeMotor.setPower(intakeActive ? INTAKE_IN_POWER : 0.0);

        // During shooting, transfer runs to keep balls staged; kicker fires only when turret is aimed & flywheel is ready
        boolean readyToLaunch = feedAndKickActive && turretAligned && flywheelReady;
        transferMotor.setPower(feedAndKickActive ? TRANSFER_FEED_POWER : 0.0);
        kicker.setPower(readyToLaunch ? KICKER_FEED_POWER : 0.0);

        double intakeServoPos = flowerIntakeLowered ? FLOWER_INTAKE_DOWN : FLOWER_INTAKE_UP;
        intakeServo1.setPosition(intakeServoPos);
        intakeServo2.setPosition(intakeServoPos);
    }

    private void stopAllHardware() {
        shooterActive = false;
        intakeActive = false;
        feedAndKickActive = false;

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
