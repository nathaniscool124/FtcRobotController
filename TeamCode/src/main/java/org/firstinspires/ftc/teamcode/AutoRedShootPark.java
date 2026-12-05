package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// All the logic lives in ShootAndParkBase. This just picks RED.
@Autonomous(name = "RED Shoot 4 + Park", group = "Auto", preselectTeleOp = "Main TeleOp")
public class AutoRedShootPark extends ShootAndParkBase {
    @Override
    protected boolean isRed() {
        return true;
    }
}
