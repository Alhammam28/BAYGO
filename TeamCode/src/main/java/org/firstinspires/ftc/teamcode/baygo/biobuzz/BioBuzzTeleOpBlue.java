package org.firstinspires.ftc.teamcode.baygo.biobuzz;

import com.baymax.baygo.util.Alliance;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "BIOBUZZ TeleOp BLUE", group = "BAYGO")
public class BioBuzzTeleOpBlue extends BioBuzzTeleOp {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
