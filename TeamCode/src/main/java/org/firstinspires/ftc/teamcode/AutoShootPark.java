package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

// Red or blue: back on your alliance wall, centered on the middle seam, facing the HIVE.
@Autonomous(name = "Shoot + Park", group = "Auto", preselectTeleOp = "Main TeleOp")
public class AutoShootPark extends LinearOpMode {

    static final double TICKS_PER_REV   = 28;
    static final double AUTO_RPM        = 3000;
    static final double RPM_TOLERANCE   = 100;
    static final double SPINUP_MAX_SEC  = 3.0;
    static final double HITTER_POWER    = -1.0;
    static final double HITTER_TIME_SEC = 4.0;
    static final double SERVO1_POWER    = 1.0;
    static final double SERVO2_POWER    = 1.0;

    static final double DRIVE_TICKS_PER_REV = 537.7;
    static final double WHEEL_DIAMETER_IN   = 4.094;
    // X-drive omni: robot moves sqrt(2) farther than the wheel surface, same forward and sideways
    static final double TICKS_PER_INCH      = DRIVE_TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_IN) / Math.sqrt(2);
    static final double STRAFE_MULTIPLIER   = 1.0;
    static final double PARK_SPEED          = 0.3;
    static final double RAMP_SEC            = 0.6;
    static final double MOVE_TIMEOUT_SEC    = 6.0;
    static final int    TOLERANCE_TICKS     = 20;

    static final double ROBOT_LENGTH_IN = 18.0;
    static final double START_X = ROBOT_LENGTH_IN / 2, START_Y = 72;
    static final double PARK_X  = 11 - 4 + ROBOT_LENGTH_IN / 2, PARK_Y = 108;

    private DcMotor[] drive;
    private DcMotorEx flywheel;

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
        drive = new DcMotor[] { fl, fr, bl, br };
        for (DcMotor m : drive) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        CRServo hitterCR = hardwareMap.tryGet(CRServo.class, "hitter");
        Servo   hitter   = hardwareMap.tryGet(Servo.class, "hitter");
        CRServo servo1CR = hardwareMap.tryGet(CRServo.class, "servo1");
        Servo   servo1   = hardwareMap.tryGet(Servo.class, "servo1");
        CRServo servo2CR = hardwareMap.tryGet(CRServo.class, "servo2");
        Servo   servo2   = hardwareMap.tryGet(Servo.class, "servo2");

        telemetry.addLine("Back on alliance wall, centered, facing HIVE. 4 POLLEN in.");
        telemetry.addData("Hitter", hitterCR != null || hitter != null ? "found" : "NOT FOUND");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        spin(servo1CR, servo1, SERVO1_POWER);
        spin(servo2CR, servo2, SERVO2_POWER);
        flywheel.setVelocity(AUTO_RPM * TICKS_PER_REV / 60.0);

        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < SPINUP_MAX_SEC
                && Math.abs(rpm() - AUTO_RPM) > RPM_TOLERANCE) {
            status("Spinning up");
        }

        spin(hitterCR, hitter, HITTER_POWER);
        t.reset();
        while (opModeIsActive() && t.seconds() < HITTER_TIME_SEC) {
            status("Shooting");
        }

        spin(hitterCR, hitter, 0);
        spin(servo1CR, servo1, 0);
        spin(servo2CR, servo2, 0);
        flywheel.setPower(0);

        driveRobot(PARK_X - START_X, -(PARK_Y - START_Y));

        for (DcMotor m : drive) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        while (opModeIsActive()) {
            status("Parked");
        }
    }

    private void driveRobot(double forwardIn, double rightIn) {
        int f = (int) Math.round(forwardIn * TICKS_PER_INCH);
        int s = (int) Math.round(rightIn * TICKS_PER_INCH * STRAFE_MULTIPLIER);
        int[] delta = { f + s, f - s, f - s, f + s };
        int maxDelta = 1;
        for (int d : delta) maxDelta = Math.max(maxDelta, Math.abs(d));

        int[] start = new int[4];
        int totalTarget = 0;
        for (int i = 0; i < 4; i++) {
            start[i] = drive[i].getCurrentPosition();
            totalTarget += Math.abs(delta[i]);
            drive[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // Plain power like teleop; encoders only measure how far we've gone
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < MOVE_TIMEOUT_SEC) {
            double ramp = Math.min(1.0, 0.25 + t.seconds() / RAMP_SEC);
            int travelled = 0;
            for (int i = 0; i < 4; i++) {
                drive[i].setPower(PARK_SPEED * ramp * delta[i] / maxDelta);
                travelled += Math.abs(drive[i].getCurrentPosition() - start[i]);
            }
            if (travelled < 10 && t.seconds() > 0.7) {
                telemetry.addLine("NO DRIVE ENCODERS. Plug in encoder cables.");
                break;
            }
            status("Parking");
            if (travelled >= totalTarget - TOLERANCE_TICKS) break;
        }
        for (DcMotor m : drive) m.setPower(0);
    }

    private double rpm() {
        return flywheel.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    private void status(String step) {
        telemetry.addData("Step", step);
        telemetry.addData("RPM", "%.0f / %.0f", rpm(), AUTO_RPM);
        telemetry.addData("FL FR BL BR", "%d %d %d %d",
                drive[0].getCurrentPosition(), drive[1].getCurrentPosition(),
                drive[2].getCurrentPosition(), drive[3].getCurrentPosition());
        telemetry.update();
        sleep(20);
    }

    private void spin(CRServo cr, Servo s, double power) {
        if (cr != null) cr.setPower(power);
        if (s != null) s.setPosition(0.5 + power * 0.5);
    }
}
