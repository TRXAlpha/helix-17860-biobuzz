package org.firstinspires.ftc.teamcode.teleop.lite;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AUTO RED AUDIENCE", group = "RED", preselectTeleOp = "TELEOP LITE RED")
public class AutoAudienceRed extends AutoAudience {
    @Override protected boolean red() { return true; }
}
