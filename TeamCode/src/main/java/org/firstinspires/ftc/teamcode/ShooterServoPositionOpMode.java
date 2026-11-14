package org.firstinspires.ftc.teamcode;

import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Finds the shooter servo positions for the two ball sizes.
 *
 * Servos can't report where they physically are, so this moves the servo and shows the position
 * it was commanded to. That number is the one to hardcode.
 *
 * Gamepad 1 (or Panels' virtual gamepad):
 *   dpad up/down    = +-0.05
 *   dpad right/left = +-0.01
 */
@TeleOp(name = "Shooter Servo Position")
public class ShooterServoPositionOpMode extends OpMode {

    private static final double START_POSITION = 0.4; // same as ShooterServo.START_POSITION
    private static final double COARSE_STEP = 0.05;
    private static final double FINE_STEP = 0.01;

    private final Gamepad prev = new Gamepad();
    private Servo servo;
    private double position = START_POSITION;

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        servo = hardwareMap.get(Servo.class, RobotConfig.SHOOTER_SERVO);
        telemetry.addData("Position", "%.2f", position);
        telemetry.addLine("Press START. The servo moves to this position.");
        telemetry.update();
    }

    @Override
    public void loop() {
        Gamepad gp = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);
        if (gp.dpad_up && !prev.dpad_up) position += COARSE_STEP;
        if (gp.dpad_down && !prev.dpad_down) position -= COARSE_STEP;
        if (gp.dpad_right && !prev.dpad_right) position += FINE_STEP;
        if (gp.dpad_left && !prev.dpad_left) position -= FINE_STEP;
        prev.copy(gp);

        // Round so repeated steps don't drift (0.4 + 0.01 = 0.41000000000000003).
        position = Range.clip(Math.round(position * 100) / 100.0, 0, 1);
        servo.setPosition(position);

        telemetry.addData("Position", "%.2f", position);
        telemetry.addLine("dpad up/down = +-0.05, right/left = +-0.01");
        telemetry.update();
    }
}
