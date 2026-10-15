package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue BioBuzz Auto", group = "Competition", preselectTeleOp = "BioBuzz TeleOp")
public class BlueBioBuzzAuto extends BioBuzzAuto {
    public BlueBioBuzzAuto() {
        super(Alliance.BLUE);
    }
}
