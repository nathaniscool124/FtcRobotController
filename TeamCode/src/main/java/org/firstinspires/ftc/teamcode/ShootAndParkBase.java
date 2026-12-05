package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * BIOBUZZ AUTO: shoot the 4 preloaded POLLEN, then drive slowly to the LOADING ZONE and PARK.
 *
 * Points this goes for (Section 10, Table 10-2):
 *   LEAVE = 3  (robot not touching the perimeter wall at end of AUTO)
 *   PARK  = 5  (robot at least partly in its LOADING ZONE at end of AUTO)
 * The park spot is chosen so the robot is partly in the zone but NOT touching the wall,
 * so it should get both.
 *
 * Hardware names and shooter numbers are copied from MainTeleOp so both stay in sync.
 *
 * ---------------- FIELD COORDINATES (inches, from Section 9 of the manual) ----------------
 * Field is 144 x 144 in, 6 x 6 TILES of 24 in.
 * Origin (0,0) = the corner where the RED alliance wall meets the AUDIENCE wall.
 *   +X points from the red wall toward the blue wall.
 *   +Y points from the audience wall toward the far wall.
 * Heading 0 deg = robot front facing +X (toward the HIVE when you start on the red wall).
 *
 *   Red LOADING ZONE  = TILE A5: x 0..11, y 96..120   (23 in wide, 11 in deep, on the red wall)
 *   Blue LOADING ZONE = TILE F2: x 133..144, y 24..48
 *   HIVE frame sits in the middle (TILES C3,C4,D3,D4). Red HIVE is the x 48..72 half.
 *
 * The field is the same after a 180 deg rotation (red <-> blue). Because of that, the
 * robot-relative moves are IDENTICAL for both alliances as long as the blue robot is placed
 * in the mirrored spot. All numbers below are written for RED. The Blue OpMode just shows
 * mirrored setup instructions.
 *
 * Starting rules (G304): robot on your own half (red: columns A-C), touching the perimeter
 * wall, NOT in the LOADING ZONE, touching exactly 4 preload POLLEN.
 */
public abstract class ShootAndParkBase extends LinearOpMode {

    // ======================= SHOOTER (same as MainTeleOp) =======================
    static final double TICKS_PER_REV   = 28;      // flywheel motor encoder
    static final double AUTO_RPM        = 3000;    // TUNE: RPM that scores from the shoot spot
    static final double RPM_TOLERANCE   = 100;     // "at speed" = within this many RPM
    static final double SPINUP_TIMEOUT_SEC  = 3.0; // max wait for first spin up
    static final double RECOVER_TIMEOUT_SEC = 1.5; // max wait for RPM to come back between shots
    static final int    BALLS_TO_SHOOT  = 4;

    static final double FEEDER_REST     = 0.0;
    static final double FEEDER_PUSH     = 0.5;
    static final double FEED_TIME_SEC   = 0.3;     // feeder servo push time (same as teleop)
    static final double FEED_PULSE_SEC  = 0.35;    // TUNE: how long loader+intake run per ball
    static final double BETWEEN_SHOTS_SEC = 0.2;   // let the feeder servo get back to rest
    static final double FINAL_CLEAR_SEC = 0.5;     // extra loader run after last shot (stuck ball)
    static final double LOADER_POWER    = 1.0;
    static final double INTAKE_POWER    = 1.0;
    static final double SERVO1_POWER    = 1.0;
    static final double SERVO2_POWER    = 1.0;
    static final double HITTER_POWER    = 1.0;
    static final boolean HITTER_ON_WHILE_SHOOTING = false; // set true if the hitter is needed to shoot

    // ======================= DRIVE =======================
    // TUNE: defaults are a goBILDA 5203 312 RPM motor (537.7 ticks/rev) with 104 mm mecanum wheels.
    static final double DRIVE_TICKS_PER_REV = 537.7;
    static final double DRIVE_GEAR_RATIO    = 1.0;   // wheel turns per motor turn (direct drive = 1)
    static final double WHEEL_DIAMETER_IN   = 4.094;
    static final double TICKS_PER_INCH =
            DRIVE_TICKS_PER_REV * DRIVE_GEAR_RATIO / (Math.PI * WHEEL_DIAMETER_IN);
    static final double STRAFE_MULTIPLIER   = 1.1;   // TUNE: mecanum strafes a bit short, bump if so
    static final int    POSITION_TOLERANCE  = 20;    // ticks, "close enough"

    static final double MOVE_SPEED   = 0.5;   // start -> shoot spot (only used if they differ)
    static final double PARK_SPEED   = 0.3;   // shoot spot -> LOADING ZONE, slow on purpose
    static final double RAMP_SEC     = 0.6;   // soft start so the robot doesn't jerk/slip
    static final double MOVE_TIMEOUT_SEC = 6.0;

    // Stop shooting and go park if AUTO has run this long (AUTO is 30 s).
    static final double PARK_NO_LATER_THAN_SEC = 22.0;

    // ======================= ROBOT SIZE =======================
    static final double ROBOT_LENGTH_IN = 18.0;  // TUNE: measure front to back
    static final double ROBOT_WIDTH_IN  = 18.0;  // TUNE: measure side to side

    // ======================= POSITIONS (RED, field inches) =======================
    // START: back of robot against the red alliance wall, facing the HIVE.
    // TUNE START_Y so the shooter lines up with the red HIVE CELL. Red CELLS are centered
    // about 9.4 in either side of y = 72 (they are 18.8 in apart), which one is up changes.
    static final double START_X = ROBOT_LENGTH_IN / 2.0;   // touching the wall
    static final double START_Y = 72.0;
    static final double START_HEADING_DEG = 0.0;            // facing +X (toward HIVE)

    // SHOOT spot. Same as START = shoot right where it starts (no move before shooting).
    // Change these to drive closer first, e.g. SHOOT_X = 30.
    static final double SHOOT_X = START_X;
    static final double SHOOT_Y = START_Y;

    // PARK spot in the red LOADING ZONE (x 0..11, y 96..120).
    static final double LOADING_ZONE_DEPTH = 11.0;
    static final double LOADING_ZONE_Y_MIN = 96.0;
    static final double LOADING_ZONE_Y_MAX = 120.0;
    static final double PARK_OVERLAP_IN    = 4.0;   // how far the robot sticks into the zone
    // Robot's near edge ends up (11 - 4) = 7 in off the wall: in the zone, not touching the wall.
    static final double PARK_X = LOADING_ZONE_DEPTH - PARK_OVERLAP_IN + ROBOT_LENGTH_IN / 2.0;
    static final double PARK_Y = (LOADING_ZONE_Y_MIN + LOADING_ZONE_Y_MAX) / 2.0;   // 108

    // ======================= HARDWARE =======================
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor[] drive;
    private DcMotorEx flywheel;
    private CRServo servo1CR, servo2CR, hitterCR, intakeCR, feederCR;
    private Servo servo1, servo2, hitter, feeder;
    private DcMotor intakeMotor, feederMotor;
    private final ElapsedTime autoTimer = new ElapsedTime();

    /** true for the Red OpMode, false for Blue. */
    protected abstract boolean isRed();

    @Override
    public void runOpMode() {
        initHardware();

        String alliance = isRed() ? "RED" : "BLUE";
        String sideWall = isRed() ? "AUDIENCE" : "FAR (non audience)";
        telemetry.addLine(alliance + " Shoot 4 + Park");
        telemetry.addLine(String.format("Back of robot against the %s alliance wall, facing the HIVE", alliance));
        telemetry.addLine(String.format("Robot center %.1f in from the %s wall", START_Y, sideWall));
        telemetry.addLine("4 POLLEN loaded. NOT in the LOADING ZONE.");
        telemetry.addData("Drive ticks/inch", "%.1f", TICKS_PER_INCH);
        telemetry.addLine("Ready. Press START.");
        telemetry.update();

        waitForStart();
        autoTimer.reset();
        if (isStopRequested()) return;

        // Same "always on" servos as teleop
        spin(servo1CR, servo1, SERVO1_POWER);
        spin(servo2CR, servo2, SERVO2_POWER);
        if (HITTER_ON_WHILE_SHOOTING) spin(hitterCR, hitter, HITTER_POWER);

        // 1) Spin up flywheel right away (it spins up while we drive, if we drive)
        flywheel.setVelocity(AUTO_RPM * TICKS_PER_REV / 60.0);

        // 2) Optional move to the shoot spot
        driveField(START_X, START_Y, SHOOT_X, SHOOT_Y, MOVE_SPEED, "To shoot spot");

        // 3) Shoot 4
        waitForRpm(SPINUP_TIMEOUT_SEC, "Spinning up");
        int shot = 0;
        while (opModeIsActive() && shot < BALLS_TO_SHOOT
                && autoTimer.seconds() < PARK_NO_LATER_THAN_SEC) {
            waitForRpm(RECOVER_TIMEOUT_SEC, "Ready shot " + (shot + 1));
            fireOne();
            shot++;
        }
        if (opModeIsActive() && FINAL_CLEAR_SEC > 0 && autoTimer.seconds() < PARK_NO_LATER_THAN_SEC) {
            setLoaderAndIntake(LOADER_POWER, INTAKE_POWER);
            sleep(ms(FINAL_CLEAR_SEC));
        }

        // Shooter off before driving
        setLoaderAndIntake(0, 0);
        flywheel.setPower(0);
        spin(hitterCR, hitter, 0);

        // 4) Drive slowly from the shoot spot to the LOADING ZONE
        driveField(SHOOT_X, SHOOT_Y, PARK_X, PARK_Y, PARK_SPEED, "Parking");

        stopAll();
        // Back to plain power mode so TeleOp drives normally
        for (DcMotor m : drive) m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        while (opModeIsActive()) {
            telemetry.addData("Done", "shot %d, parked at %.1fs", shot, autoTimer.seconds());
            telemetry.update();
            sleep(50);
        }
    }

    // ---------------------------------------------------------------- hardware setup
    private void initHardware() {
        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");
        drive = new DcMotor[] { frontLeft, frontRight, backLeft, backRight };

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : drive) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down, don't slam

        servo1CR = hardwareMap.tryGet(CRServo.class, "servo1");
        servo1   = hardwareMap.tryGet(Servo.class, "servo1");
        servo2CR = hardwareMap.tryGet(CRServo.class, "servo2");
        servo2   = hardwareMap.tryGet(Servo.class, "servo2");
        hitterCR = hardwareMap.tryGet(CRServo.class, "hitter");
        hitter   = hardwareMap.tryGet(Servo.class, "hitter");

        intakeMotor = hardwareMap.tryGet(DcMotor.class, "intake");
        intakeCR    = hardwareMap.tryGet(CRServo.class, "intake");
        if (intakeMotor == null && intakeCR == null) {
            intakeMotor = hardwareMap.tryGet(DcMotor.class, "intakeRight");
            intakeCR    = hardwareMap.tryGet(CRServo.class, "intakeRight");
        }

        feederCR    = hardwareMap.tryGet(CRServo.class, "feeder");
        feederMotor = hardwareMap.tryGet(DcMotor.class, "feeder");
        feeder      = hardwareMap.tryGet(Servo.class, "feeder");
        if (feeder != null) feeder.setPosition(FEEDER_REST);
    }

    // ---------------------------------------------------------------- shooting
    private double rpm() {
        return flywheel.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    /** Waits until the flywheel holds speed for a few loops in a row, or the timeout runs out. */
    private void waitForRpm(double timeoutSec, String label) {
        ElapsedTime t = new ElapsedTime();
        int goodLoops = 0;
        while (opModeIsActive() && t.seconds() < timeoutSec
                && autoTimer.seconds() < PARK_NO_LATER_THAN_SEC) {
            if (Math.abs(rpm() - AUTO_RPM) < RPM_TOLERANCE) {
                goodLoops++;
                if (goodLoops >= 3) return;
            } else {
                goodLoops = 0;
            }
            telemetry.addData("Step", label);
            telemetry.addData("RPM", "%.0f / %.0f", rpm(), AUTO_RPM);
            telemetry.update();
            sleep(20);
        }
    }

    /** One ball: push feeder servo and pulse loader + intake, like a short indexer (right trigger) press. */
    private void fireOne() {
        if (feeder != null) feeder.setPosition(FEEDER_PUSH);
        setLoaderAndIntake(LOADER_POWER, INTAKE_POWER);
        sleep(ms(FEED_TIME_SEC));
        if (feeder != null) feeder.setPosition(FEEDER_REST);
        sleep(ms(Math.max(0, FEED_PULSE_SEC - FEED_TIME_SEC)));
        setLoaderAndIntake(0, 0);
        sleep(ms(BETWEEN_SHOTS_SEC));
    }

    private void setLoaderAndIntake(double loader, double intake) {
        if (feederCR != null) feederCR.setPower(loader);
        if (feederMotor != null) feederMotor.setPower(loader);
        if (intakeMotor != null) intakeMotor.setPower(intake);
        if (intakeCR != null) intakeCR.setPower(intake);
    }

    // ---------------------------------------------------------------- driving
    /**
     * Drives in a straight line between two field points (inches) without turning.
     * The field move is turned into robot forward/strafe using the robot's heading.
     */
    private void driveField(double fromX, double fromY, double toX, double toY,
                            double speed, String label) {
        double dx = toX - fromX;
        double dy = toY - fromY;
        double h = Math.toRadians(START_HEADING_DEG);
        double forward = dx * Math.cos(h) + dy * Math.sin(h);
        double left    = -dx * Math.sin(h) + dy * Math.cos(h);
        driveRobot(forward, -left, speed, label);
    }

    /** Mecanum encoder move. forwardIn > 0 = forward, rightIn > 0 = strafe right. */
    private void driveRobot(double forwardIn, double rightIn, double speed, String label) {
        int f = (int) Math.round(forwardIn * TICKS_PER_INCH);
        int s = (int) Math.round(rightIn * TICKS_PER_INCH * STRAFE_MULTIPLIER);
        // Same mixing as MainTeleOp: FL = axial + lateral, FR = axial - lateral, etc.
        int[] delta = { f + s, f - s, f - s, f + s };   // FL, FR, BL, BR

        int maxDelta = 0;
        for (int d : delta) maxDelta = Math.max(maxDelta, Math.abs(d));
        if (maxDelta < POSITION_TOLERANCE) return;      // nothing to do

        int[] target = new int[4];
        for (int i = 0; i < 4; i++) {
            target[i] = drive[i].getCurrentPosition() + delta[i];
            drive[i].setTargetPosition(target[i]);       // must be set BEFORE RUN_TO_POSITION
            drive[i].setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }

        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < MOVE_TIMEOUT_SEC) {
            double ramp = Math.min(1.0, 0.25 + t.seconds() / RAMP_SEC);
            boolean allThere = true;
            for (int i = 0; i < 4; i++) {
                // Each wheel's power is scaled by its distance so diagonal moves stay straight
                double p = speed * ramp * Math.abs(delta[i]) / (double) maxDelta;
                drive[i].setPower(p);
                if (Math.abs(target[i] - drive[i].getCurrentPosition()) > POSITION_TOLERANCE) {
                    allThere = false;
                }
            }
            telemetry.addData("Step", label);
            telemetry.addData("Move", "fwd %.1f in, right %.1f in", forwardIn, rightIn);
            telemetry.addData("FL FR BL BR", "%d %d %d %d",
                    frontLeft.getCurrentPosition(), frontRight.getCurrentPosition(),
                    backLeft.getCurrentPosition(), backRight.getCurrentPosition());
            telemetry.update();
            if (allThere) break;
        }

        for (DcMotor m : drive) m.setPower(0);
        for (DcMotor m : drive) m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // ---------------------------------------------------------------- helpers
    private void stopAll() {
        for (DcMotor m : drive) m.setPower(0);
        flywheel.setPower(0);
        setLoaderAndIntake(0, 0);
        spin(servo1CR, servo1, 0);
        spin(servo2CR, servo2, 0);
        spin(hitterCR, hitter, 0);
        if (feeder != null) feeder.setPosition(FEEDER_REST);
    }

    private static long ms(double sec) {
        return (long) (sec * 1000);
    }

    // Same helper as MainTeleOp: works for CR servo or regular servo
    private void spin(CRServo cr, Servo s, double power) {
        if (cr != null) cr.setPower(power);
        if (s != null) s.setPosition(0.5 + power * 0.5);
    }
}
