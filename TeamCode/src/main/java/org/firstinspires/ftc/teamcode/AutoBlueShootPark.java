package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// All the logic lives in ShootAndParkBase. This just picks BLUE.
// The field is mirrored by a 180 deg rotation, so the robot does the exact same moves,
// it just has to be placed in the mirrored spot (the init screen tells you where).
@Autonomous(name = "BLUE Shoot 4 + Park", group = "Auto", preselectTeleOp = "Main TeleOp")
public class AutoBlueShootPark extends ShootAndParkBase {
    @Override
    protected boolean isRed() {
        return false;
    }
}
