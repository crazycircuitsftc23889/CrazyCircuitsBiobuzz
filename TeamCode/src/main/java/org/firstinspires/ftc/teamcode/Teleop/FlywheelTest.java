package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "Flywheel Test")
public class FlywheelTest extends OpMode {
    private static final double SHOOTER_POWER = 0.5;

    private DcMotorEx shooterMotor;

    @Override
    public void init() {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "Shooter");
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setCurrentAlert(8.0, CurrentUnit.AMPS);

        telemetry.addData("Status", "Initialized - Hold A to run flywheel");
    }

    @Override
    public void loop() {
        boolean runFlywheel = gamepad1.a || gamepad2.a;
        double power = runFlywheel ? SHOOTER_POWER : 0.0;
        shooterMotor.setPower(power);

        telemetry.addData("Flywheel Running", runFlywheel);
        telemetry.addData("Shooter Power", "%.2f", power);
        telemetry.addData("Shooter Velocity (ticks/s)", "%.1f", shooterMotor.getVelocity());
        telemetry.addData("Shooter Current (A)", "%.2f", shooterMotor.getCurrent(CurrentUnit.AMPS));
    }

    @Override
    public void stop() {
        if (shooterMotor != null) {
            shooterMotor.setPower(0.0);
        }
    }
}
