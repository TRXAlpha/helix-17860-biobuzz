package org.firstinspires.ftc.teamcode.teleop.lite;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AUTO RED FAR", group = "RED", preselectTeleOp = "TELEOP LITE RED")
public class AutoFarRed extends AutoFar {
    @Override protected boolean red() { return true; }
}
