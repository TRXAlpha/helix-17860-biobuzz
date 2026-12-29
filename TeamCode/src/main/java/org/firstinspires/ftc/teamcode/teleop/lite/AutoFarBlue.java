package org.firstinspires.ftc.teamcode.teleop.lite;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AUTO BLUE FAR", group = "BLUE", preselectTeleOp = "TELEOP LITE BLUE")
public class AutoFarBlue extends AutoAudience {
    @Override protected boolean red() { return false; }
}
