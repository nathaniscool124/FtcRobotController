package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

// Y flywheel | RT indexer fwd | RB indexer rev | A intake | B hitter | LT slow | dpad up/down RPM
@TeleOp(name = "Main TeleOp", group = "TeleOp")
public class MainTeleOp extends LinearOpMode {

    static final double TICKS_PER_REV   = 28;
    static final double START_RPM       = 3000;
    static final double MAX_RPM         = 5800;
    static final double RPM_STEP        = 100;
    static final double RPM_TOLERANCE   = 100;
    static final double SLOW_MODE_SCALE = 0.4;
    static final double DEADZONE        = 0.1;
    static final double FEEDER_REST     = 0.0;
    static final double FEEDER_PUSH     = 0.5;
    static final double FEED_TIME_SEC   = 0.3;
    static final double INDEXER_POWER   = 1.0;
    static final double INTAKE_POWER    = 1.0;
    static final double SERVO1_POWER    = 1.0;
    static final double SERVO2_POWER    = 1.0;
    static final double HITTER_POWER    = -1.0;

    @Override
    public void runOpMode() {
        DcMotor frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        DcMotor backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        DcMotor backRight  = hardwareMap.get(DcMotor.class, "backRight");
        DcMotor[] drive = { frontLeft, frontRight, backLeft, backRight };

        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : drive) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        CRServo servo1CR = hardwareMap.tryGet(CRServo.class, "servo1");
        Servo   servo1   = hardwareMap.tryGet(Servo.class, "servo1");
        CRServo servo2CR = hardwareMap.tryGet(CRServo.class, "servo2");
        Servo   servo2   = hardwareMap.tryGet(Servo.class, "servo2");
        CRServo hitterCR = hardwareMap.tryGet(CRServo.class, "hitter");
        Servo   hitter   = hardwareMap.tryGet(Servo.class, "hitter");

        DcMotor intakeMotor = hardwareMap.tryGet(DcMotor.class, "intake");
        CRServo intakeCR    = hardwareMap.tryGet(CRServo.class, "intake");
        Servo   intakeServo = hardwareMap.tryGet(Servo.class, "intake");
        if (intakeMotor == null && intakeCR == null && intakeServo == null) {
            intakeMotor = hardwareMap.tryGet(DcMotor.class, "intakeRight");
            intakeCR    = hardwareMap.tryGet(CRServo.class, "intakeRight");
            intakeServo = hardwareMap.tryGet(Servo.class, "intakeRight");
        }

        CRServo feederCR    = hardwareMap.tryGet(CRServo.class, "feeder");
        DcMotor feederMotor = hardwareMap.tryGet(DcMotor.class, "feeder");
        Servo   feeder      = hardwareMap.tryGet(Servo.class, "feeder");
        if (feeder != null) feeder.setPosition(FEEDER_REST);

        String intakeType  = spinnerType(intakeMotor, intakeCR, intakeServo);
        String servo1Type  = spinnerType(null, servo1CR, servo1);
        String servo2Type  = spinnerType(null, servo2CR, servo2);
        String hitterType  = spinnerType(null, hitterCR, hitter);
        String indexerType = feederMotor != null ? "MOTOR" : feederCR != null ? "CR SERVO"
                           : feeder != null ? "SERVO" : "NOT FOUND";

        ElapsedTime feedTimer = new ElapsedTime();
        boolean feeding = false;
        boolean flywheelOn = false;
        boolean intakeOn = false;
        boolean hitterOn = false;
        boolean wasAtSpeed = false;
        double targetRPM = START_RPM;
        boolean lastY = false, lastA = false, lastB = false, lastUp = false, lastDown = false, lastRT = false;

        telemetry.addLine("Ready. Press START.");
        telemetry.addData("Intake", intakeType);
        telemetry.addData("servo1", servo1Type);
        telemetry.addData("servo2", servo2Type);
        telemetry.addData("Hitter", hitterType);
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            Gamepad driver = gamepad1;
            if (sticksIdle(gamepad1) && !sticksIdle(gamepad2)) driver = gamepad2;

            double axial   = deadzone(-driver.left_stick_y);
            double lateral = deadzone(driver.left_stick_x);
            double turn    = deadzone(driver.right_stick_x);

            double fl = axial + lateral + turn;
            double fr = axial - lateral - turn;
            double bl = axial - lateral + turn;
            double br = axial + lateral - turn;
            double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                                                Math.max(Math.abs(bl), Math.abs(br))));
            double speed = (gamepad1.left_trigger > 0.5 || gamepad2.left_trigger > 0.5) ? SLOW_MODE_SCALE : 1.0;

            frontLeft.setPower(fl / max * speed);
            frontRight.setPower(fr / max * speed);
            backLeft.setPower(bl / max * speed);
            backRight.setPower(br / max * speed);

            boolean y    = gamepad1.y || gamepad2.y;
            boolean a    = gamepad1.a || gamepad2.a;
            boolean b    = gamepad1.b || gamepad2.b;
            boolean up   = gamepad1.dpad_up || gamepad2.dpad_up;
            boolean down = gamepad1.dpad_down || gamepad2.dpad_down;
            boolean rt   = gamepad1.right_trigger > 0.5 || gamepad2.right_trigger > 0.5;
            boolean rb   = gamepad1.right_bumper || gamepad2.right_bumper;

            if (y && !lastY) flywheelOn = !flywheelOn;
            if (a && !lastA) intakeOn = !intakeOn;
            if (b && !lastB) hitterOn = !hitterOn;
            if (up && !lastUp) targetRPM += RPM_STEP;
            if (down && !lastDown) targetRPM -= RPM_STEP;
            targetRPM = Math.max(0, Math.min(MAX_RPM, targetRPM));

            if (flywheelOn) {
                flywheel.setVelocity(targetRPM * TICKS_PER_REV / 60.0);
            } else {
                flywheel.setPower(0);
            }
            double currentRPM = flywheel.getVelocity() * 60.0 / TICKS_PER_REV;
            boolean atSpeed = flywheelOn && Math.abs(currentRPM - targetRPM) < RPM_TOLERANCE;
            if (atSpeed && !wasAtSpeed) {
                gamepad1.rumble(200);
                gamepad2.rumble(200);
            }
            wasAtSpeed = atSpeed;

            double indexPower = rt ? INDEXER_POWER : rb ? -INDEXER_POWER : 0;
            if (feederCR != null) feederCR.setPower(indexPower);
            if (feederMotor != null) feederMotor.setPower(indexPower);

            if (rt && !lastRT && !feeding && feeder != null) {
                feeder.setPosition(FEEDER_PUSH);
                feedTimer.reset();
                feeding = true;
            }
            if (feeding && feedTimer.seconds() > FEED_TIME_SEC) {
                feeder.setPosition(FEEDER_REST);
                feeding = false;
            }

            double intakePower = intakeOn ? INTAKE_POWER : 0;
            if (intakeMotor != null) intakeMotor.setPower(intakePower);
            if (intakeCR != null) intakeCR.setPower(intakePower);

            spin(servo1CR, servo1, SERVO1_POWER);
            spin(servo2CR, servo2, SERVO2_POWER);
            spin(hitterCR, hitter, hitterOn ? HITTER_POWER : 0);

            lastY = y; lastA = a; lastB = b; lastUp = up; lastDown = down; lastRT = rt;

            telemetry.addData("Shooter", atSpeed ? "READY" : flywheelOn ? "SPINNING UP" : "OFF");
            telemetry.addData("RPM", "%.0f / %.0f", currentRPM, targetRPM);
            telemetry.addData("Indexer", "%s (%s)", rt ? "FWD" : rb ? "REV" : "off", indexerType);
            telemetry.addData("Intake", "%s (%s)", intakeOn ? "ON" : "OFF", intakeType);
            telemetry.addData("Hitter", "%s (%s)", hitterOn ? "ON" : "OFF", hitterType);
            telemetry.addData("servo1", servo1Type);
            telemetry.addData("servo2", servo2Type);
            telemetry.addData("Driving", driver == gamepad1 ? "GP1" : "GP2");
            telemetry.update();
        }
    }

    private boolean sticksIdle(Gamepad g) {
        return Math.abs(g.left_stick_x) < DEADZONE && Math.abs(g.left_stick_y) < DEADZONE
            && Math.abs(g.right_stick_x) < DEADZONE;
    }

    private double deadzone(double v) {
        return Math.abs(v) < DEADZONE ? 0 : v;
    }

    // Regular servos can't spin continuously, so flag them
    private String spinnerType(DcMotor motor, CRServo cr, Servo s) {
        if (motor != null) return "MOTOR";
        if (cr != null) return "CR SERVO";
        if (s != null) return "SERVO: set to Continuous Rotation in config";
        return "NOT FOUND";
    }

    private void spin(CRServo cr, Servo s, double power) {
        if (cr != null) cr.setPower(power);
        if (s != null) s.setPosition(0.5 + power * 0.5);
    }
}
