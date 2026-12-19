package org.firstinspires.ftc.teamcode.Teleop;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.MecanumDrive;

@TeleOp(name = "BlueTestTeleOp")
public class BlueTeleop extends OpMode {
    private static final int LIMELIGHT_PIPELINE = 9;
    private static final Pose2d TARGET_POSE = new Pose2d(24, 5, 0);

    // Axon MAX MK2 & Axon MINI full PWM range (500-2500 us -> ~360 deg positional travel)
    private static final double AXON_PWM_LOWER_US = 500.0;
    private static final double AXON_PWM_UPPER_US = 2500.0;
    private static final double AXON_RANGE_DEGREES = 360.0;

    // Shooter flywheel feedforward + PID settings
    private static final double SHOOTER_KF = 0.00042;
    private static final double SHOOTER_MAX_POWER = 0.9;
    private static final double SHOOTER_TARGET_VELOCITY = 1800.0; // ticks/sec; tune for desired shot distance
    private static final double TRIGGER_DEADZONE = 0.05;

    private MecanumDrive drive;
    private NormalizedColorSensor colorSensor;
    private Limelight3A limelight;
    public DcMotor intakeMotor = null;
    public DcMotorEx shooterMotor = null;
    public DcMotor transferMotor = null;
    public Servo intakeServo1 = null;
    public Servo intakeServo2 = null;
    public Servo compressionHood1 = null;
    public Servo compressionHood2 = null;
    public Servo turret = null;
    public DcMotor kicker = null;
    private PIDController pidController;

    public enum DetectedColor {
        RED,
        BLUE,
        YELLOW,
        UNKNOWN
    }

    @Override
    public void init() {
        drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, "ColorSensor");
        colorSensor.setGain(12);
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.start();

        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "Shooter");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");
        intakeServo1 = hardwareMap.get(Servo.class, "intakeServo1");
        intakeServo2 = hardwareMap.get(Servo.class, "intakeServo2");
        compressionHood1 = hardwareMap.get(Servo.class, "compressionhood1");
        compressionHood2 = hardwareMap.get(Servo.class, "compressionhood2");
        turret = hardwareMap.get(Servo.class, "turret");
        kicker = hardwareMap.get(DcMotor.class, "kicker");

        // One-time motor configuration
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        transferMotor.setDirection(DcMotor.Direction.FORWARD);

        // REVERSE makes positive power/velocity spin clockwise; switch to FORWARD if your flywheel spins CCW
        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setCurrentAlert(8.0, CurrentUnit.AMPS);

        // Configure Axon servos for full 500-2500 us PWM range
        configureAxonPwmRange(compressionHood1);
        configureAxonPwmRange(compressionHood2);
        configureAxonPwmRange(turret);

        // Facing compression hood servos must spin in opposite shaft directions so the hood moves smoothly
        compressionHood1.setDirection(Servo.Direction.FORWARD);
        compressionHood2.setDirection(Servo.Direction.REVERSE);

        // Starting servo positions
        intakeServo1.setPosition(0.0);
        intakeServo2.setPosition(0.0);
        compressionHood1.setPosition(0.0);
        compressionHood2.setPosition(0.0);
        turret.setPosition(0.5);

        pidController = new PIDController(0.001, 0.0006, 0);
    }

    @Override
    public void start() {
        pidController.reset();
    }

    @Override
    public void loop() {
        drive.updatePoseEstimate();

        // Moving Robot Around
        drive.setDrivePowers(
                new PoseVelocity2d(new Vector2d(
                        -gamepad1.left_stick_y, -gamepad1.left_stick_x), -gamepad1.right_stick_x)
        );

        // Limelight tracking (guarded against null/invalid frames)
        LLResult result = limelight.getLatestResult();
        double tX = 0.0;
        double tY = 0.0;
        double tA = 0.0;
        boolean hasTarget = result != null && result.isValid();
        if (hasTarget) {
            tX = result.getTx();
            tY = result.getTy();
            tA = result.getTa();
        }

        // Shooter flywheel control (feedforward + PID when holding gamepad2.a, coasts when released)
        double currentVelocity = shooterMotor.getVelocity();
        double shooterPower = 0.0;
        if (gamepad2.a) {
            double feedforward = SHOOTER_TARGET_VELOCITY * SHOOTER_KF;
            double pidCorrection = pidController.calculate(currentVelocity, SHOOTER_TARGET_VELOCITY);
            shooterPower = Range.clip(feedforward + pidCorrection, 0.0, SHOOTER_MAX_POWER);
        } else {
            pidController.reset();
        }
        shooterMotor.setPower(shooterPower);

        // Intake, transfer, and kicker controls (flush on gamepad2.y takes priority so motors never overwrite each other)
        if (gamepad2.y) {
            // Flush button in case of a wrong intake
            intakeMotor.setPower(1.0);
            transferMotor.setPower(1.0);
            kicker.setPower(1.0);
        } else {
            // Intake control
            if (gamepad2.right_trigger > TRIGGER_DEADZONE) {
                intakeMotor.setPower(-1.0);
            } else if (gamepad2.left_trigger > TRIGGER_DEADZONE) {
                intakeMotor.setPower(1.0); // reverse intake
            } else {
                intakeMotor.setPower(0.0);
            }

            // Transfer control
            if (gamepad2.right_bumper) {
                transferMotor.setPower(-1.0);
            } else if (gamepad2.left_bumper) {
                transferMotor.setPower(1.0); // reverse transfer
            } else {
                transferMotor.setPower(0.0);
            }

            // Kicker control
            if (gamepad2.x) {
                kicker.setPower(-1.0);
            } else {
                kicker.setPower(0.0);
            }
        }

        // Flower intake control
        if (gamepad2.b) {
            intakeServo1.setPosition(0.4);
            intakeServo2.setPosition(0.4);
        } else {
            intakeServo1.setPosition(0.0);
            intakeServo2.setPosition(0.0);
        }

        // Adjustable compression hood control (Blue alliance)
        DetectedColor color = detectColors(telemetry);
        if (color == DetectedColor.BLUE) {
            compressionHood1.setPosition(0.5);
            compressionHood2.setPosition(0.5);
        } else {
            compressionHood1.setPosition(0.0);
            compressionHood2.setPosition(0.0);
        }

        // Turret aiming (centered at 0.5, clamped safely to [0.0, 1.0])
        double turretAngle = calcTurretAngle(TARGET_POSE, telemetry);
        if (gamepad2.a) {
            double turretPosition = Range.clip(0.5 + (turretAngle / AXON_RANGE_DEGREES), 0.0, 1.0);
            turret.setPosition(turretPosition);
        }

        telemetry.addData("DetectedColor", color);
        telemetry.addData("Shooter Power", "%.2f", shooterPower);
        telemetry.addData("Shooter Velocity", "%.1f", currentVelocity);
        telemetry.addData("Limelight Valid", hasTarget);
        telemetry.addData("Target x", tX);
        telemetry.addData("Target y", tY);
        telemetry.addData("a", tA);
    }

    @Override
    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }

    public DetectedColor detectColors(Telemetry telemetry) {
        NormalizedRGBA colors = colorSensor.getNormalizedColors();
        if (colors.alpha <= 0.001f) {
            return DetectedColor.UNKNOWN;
        }

        float normRed = colors.red / colors.alpha;
        float normGreen = colors.green / colors.alpha;
        float normBlue = colors.blue / colors.alpha;

        telemetry.addData("red", normRed);
        telemetry.addData("green", normGreen);
        telemetry.addData("blue", normBlue);

        if (normRed > 0.1 && normGreen < normRed && normBlue < normRed) {
            return DetectedColor.RED;
        } else if (normGreen > 0.2 && normGreen > normRed && normBlue < normGreen) {
            return DetectedColor.YELLOW;
        } else if (normRed < normBlue && normGreen < normBlue && normBlue > 0.1) {
            return DetectedColor.BLUE;
        }
        return DetectedColor.UNKNOWN;
    }

    public double calcTurretAngle(Pose2d target, Telemetry telemetry) {
        Pose2d currentPose = drive.localizer.getPose();

        double robotX = currentPose.position.x;
        double robotY = currentPose.position.y;
        double robotHeadingDeg = Math.toDegrees(currentPose.heading.toDouble());

        telemetry.addData("X", robotX);
        telemetry.addData("Y", robotY);
        telemetry.addData("heading", robotHeadingDeg);

        double deltaX = target.position.x - robotX;
        double deltaY = target.position.y - robotY;

        // Angle to target relative to the robot's current heading, normalized to [-180, 180]
        double fieldAngleDeg = Math.toDegrees(Math.atan2(deltaY, deltaX));
        double targetAngle = AngleUnit.normalizeDegrees(fieldAngleDeg - robotHeadingDeg);

        telemetry.addData("Target Angle", targetAngle);

        return targetAngle;
    }

    private static void configureAxonPwmRange(Servo servo) {
        if (servo instanceof PwmControl) {
            PwmControl pwmControl = (PwmControl) servo;
            pwmControl.setPwmRange(new PwmControl.PwmRange(AXON_PWM_LOWER_US, AXON_PWM_UPPER_US));
            pwmControl.setPwmEnable();
        }
    }
}
