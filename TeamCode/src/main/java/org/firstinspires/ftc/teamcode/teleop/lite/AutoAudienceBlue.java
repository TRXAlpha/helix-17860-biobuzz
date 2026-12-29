package org.firstinspires.ftc.teamcode.teleop.lite;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AUTO AUDIENCE BLUE", group = "BLUE", preselectTeleOp = "TELEOP LITE BLUE")
public class AutoAudienceBlue extends AutoAudience {
    @Override protected boolean red() { return false; }
}
