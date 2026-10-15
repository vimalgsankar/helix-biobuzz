package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red BioBuzz Auto", group = "Competition", preselectTeleOp = "BioBuzz TeleOp")
public class RedBioBuzzAuto extends BioBuzzAuto {
    public RedBioBuzzAuto() {
        super(Alliance.RED);
    }
}
