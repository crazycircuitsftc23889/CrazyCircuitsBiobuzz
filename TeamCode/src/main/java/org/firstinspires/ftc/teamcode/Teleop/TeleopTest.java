package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "TeleopTest")
public class TeleopTest extends OpMode {
    // Axon MAX MK2 & Axon MINI full PWM range (500-2500 us -> ~360 deg positional travel)
    private static final double AXON_PWM_LOWER_US = 500.0;
    private static final double AXON_PWM_UPPER_US = 2500.0;
    private static final double AXON_RANGE_DEGREES = 360.0;

    // Compression hood positions (Axon MAX MK2)
    private static final double HOOD_HOME_POS = 0.0;
    private static final double HOOD_180_POS = 180.0 / AXON_RANGE_DEGREES; // 0.5

    // Turret settings (Axon MINI)
    private static final double TURRET_MIN_POS = 0.0;
    private static final double TURRET_MAX_POS = 1.0;
    private static final double TURRET_START_POS = 0.5;
    private static final double TURRET_SPEED = 10.0; // position units/sec (~216 deg/sec)
    private static final double TRIGGER_DEADZONE = 0.05;

    // Shooter feedforward + PID settings (copied from BlueTeleop)
    private static final double SHOOTER_KF = 0.00042;
    private static final double SHOOTER_MAX_POWER = 0.9;
    private static final double SHOOTER_TARGET_VELOCITY = 0.0;
    private static final boolean USE_SHOOTER_PID = false;

    public DcMotorEx shooterMotor = null;
    public Servo compressionHood1 = null;
    public Servo compressionHood2 = null;
    public Servo turret = null;

    private PIDController pidController;
    private ElapsedTime loopTimer;
    private double turretPosition = TURRET_START_POS;

    @Override
    public void init() {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "Shooter");
        compressionHood1 = hardwareMap.get(Servo.class, "compressionhood1");
        compressionHood2 = hardwareMap.get(Servo.class, "compressionhood2");
        turret = hardwareMap.get(Servo.class, "turret");

        // Shooter motor setup (copied from BlueTeleop)
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterMotor.setCurrentAlert(8.0, CurrentUnit.AMPS);

        pidController = new PIDController(0.001, 0.0006, 0);

        // Unlock full 500-2500 us PWM range and ensure PWM is enabled for Axon servos
        configureAxonPwmRange(compressionHood1);
        configureAxonPwmRange(compressionHood2);
        configureAxonPwmRange(turret);

        // Uncomment if either servo is mounted mirrored / moves the wrong direction:
        // compressionHood2.setDirection(Servo.Direction.REVERSE);
        // turret.setDirection(Servo.Direction.REVERSE);

        // Starting servo positions
        compressionHood1.setPosition(HOOD_HOME_POS);
        compressionHood2.setPosition(HOOD_HOME_POS);
        turretPosition = TURRET_START_POS;
        turret.setPosition(turretPosition);

        loopTimer = new ElapsedTime();
    }

    @Override
    public void start() {
        loopTimer.reset();
        pidController.reset();
    }

    @Override
    public void loop() {
        double dt = Range.clip(loopTimer.seconds(), 0.001, 0.1);
        loopTimer.reset();

        // Support testing from either gamepad1 or gamepad2
        boolean shootPressed = gamepad1.a || gamepad2.a;
        boolean hoodPressed = gamepad1.y || gamepad2.y;
        double rightTrigger = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);
        double leftTrigger = Math.max(gamepad1.left_trigger, gamepad2.left_trigger);
        boolean rightBumper = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean leftBumper = gamepad1.left_bumper || gamepad2.left_bumper;

        // Shooter control (copied from BlueTeleop)
        double currentVelocity = shooterMotor.getVelocity();
        double targetVelocity = shootPressed ? SHOOTER_TARGET_VELOCITY : 0.0;
        double feedforward = targetVelocity * SHOOTER_KF;
        double pidCorrection = pidController.calculate(currentVelocity, targetVelocity);
        double totalPower = Range.clip(feedforward + pidCorrection, 0.0, SHOOTER_MAX_POWER);

        double shooterPower;
        if (shootPressed) {
            shooterPower = USE_SHOOTER_PID ? totalPower : -1.0;
        } else {
            shooterPower = 0.0;
        }
        shooterMotor.setPower(shooterPower);

        // Compression hood control: hold Y to move both Axon MAX MK2 servos 180 degrees
        if (hoodPressed) {
            compressionHood1.setPosition(HOOD_180_POS);
            compressionHood2.setPosition(HOOD_180_POS);
        } else {
            compressionHood1.setPosition(HOOD_HOME_POS);
            compressionHood2.setPosition(HOOD_HOME_POS);
        }

        // Turret control (Axon MINI):
        // Right trigger / right bumper moves right; left trigger / left bumper moves left
        double rightInput = rightBumper ? 1.0 : (rightTrigger > TRIGGER_DEADZONE ? rightTrigger : 0.0);
        double leftInput = leftBumper ? 1.0 : (leftTrigger > TRIGGER_DEADZONE ? leftTrigger : 0.0);
        turretPosition += (rightInput - leftInput) * TURRET_SPEED * dt;

        // D-pad quick jump tests (helps verify large steps vs. slow ramp)
        if (gamepad1.dpad_right || gamepad2.dpad_right) {
            turretPosition = 0.75;
        } else if (gamepad1.dpad_left || gamepad2.dpad_left) {
            turretPosition = 0.25;
        } else if (gamepad1.dpad_up || gamepad2.dpad_up) {
            turretPosition = TURRET_START_POS;
        }

        turretPosition = Range.clip(turretPosition, TURRET_MIN_POS, TURRET_MAX_POS);
        turret.setPosition(turretPosition);

        boolean turretPwmEnabled = !(turret instanceof PwmControl) || ((PwmControl) turret).isPwmEnabled();

        telemetry.addData("Shooter Power", "%.2f", shooterPower);
        telemetry.addData("Shooter Velocity (ticks/s)", "%.1f", currentVelocity);
        telemetry.addData("Shooter Current (A)", "%.2f", shooterMotor.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Hood Target", hoodPressed ? "180 deg (0.5)" : "0 deg (0.0)");
        telemetry.addData("Turret Inputs", "LT=%.2f RT=%.2f LB=%b RB=%b", leftTrigger, rightTrigger, leftBumper, rightBumper);
        telemetry.addData("Turret Pos", "target=%.3f actual=%.3f (%.1f deg)",
                turretPosition, turret.getPosition(), turretPosition * AXON_RANGE_DEGREES);
        telemetry.addData("Turret PWM Enabled", turretPwmEnabled);
        telemetry.addData("Loop dt (ms)", "%.1f", dt * 1000.0);
    }

    private static void configureAxonPwmRange(Servo servo) {
        if (servo instanceof PwmControl) {
            PwmControl pwmControl = (PwmControl) servo;
            pwmControl.setPwmRange(new PwmControl.PwmRange(AXON_PWM_LOWER_US, AXON_PWM_UPPER_US));
            pwmControl.setPwmEnable();
        }
    }
}
