package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

// Robot on a box. Hold A=frontLeft B=frontRight X=backLeft Y=backRight. Wheel should spin forward and its number go UP.
@TeleOp(name = "Motor Test", group = "Test")
public class MotorTest extends LinearOpMode {

    static final double TEST_POWER = 0.3;

    @Override
    public void runOpMode() {
        DcMotor fl = hardwareMap.get(DcMotor.class, "frontLeft");
        DcMotor fr = hardwareMap.get(DcMotor.class, "frontRight");
        DcMotor bl = hardwareMap.get(DcMotor.class, "backLeft");
        DcMotor br = hardwareMap.get(DcMotor.class, "backRight");
        fl.setDirection(DcMotorSimple.Direction.FORWARD);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setDirection(DcMotorSimple.Direction.REVERSE);
        DcMotor[] drive = { fl, fr, bl, br };
        for (DcMotor m : drive) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addLine("Robot on a box. Hold A, B, X, Y one at a time.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            fl.setPower(gamepad1.a ? TEST_POWER : 0);
            fr.setPower(gamepad1.b ? TEST_POWER : 0);
            bl.setPower(gamepad1.x ? TEST_POWER : 0);
            br.setPower(gamepad1.y ? TEST_POWER : 0);

            telemetry.addLine("A frontLeft | B frontRight | X backLeft | Y backRight");
            telemetry.addData("frontLeft",  fl.getCurrentPosition());
            telemetry.addData("frontRight", fr.getCurrentPosition());
            telemetry.addData("backLeft",   bl.getCurrentPosition());
            telemetry.addData("backRight",  br.getCurrentPosition());
            telemetry.update();
        }
    }
}
