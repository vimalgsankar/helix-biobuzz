package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.BallSensor;

/**
 * Shows the ball the color sensor sees on the goBILDA RGB Indicator Light:
 * yellow = pollen, red = red nectar, blue = blue nectar, off = no ball.
 * Telemetry goes to the Driver Station and Panels (http://192.168.43.1:8001).
 */
@TeleOp(name = "Color Sensor + RGB Light Test")
public class ColorLightTestOpMode extends OpMode {

    // goBILDA RGB light is driven like a servo; these positions pick its color
    private static final double LIGHT_OFF = 0.0;
    private static final double LIGHT_RED = 0.277;
    private static final double LIGHT_YELLOW = 0.388;
    private static final double LIGHT_BLUE = 0.611;

    private BallSensor ballSensor;
    private Servo light;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        ballSensor = new BallSensor(hardwareMap);
        light = hardwareMap.get(Servo.class, RobotConfig.RGB_LIGHT);
        light.setPosition(LIGHT_OFF);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        BallSensor.Ball ball = ballSensor.read();

        switch (ball) {
            case POLLEN:      light.setPosition(LIGHT_YELLOW); break;
            case RED_NECTAR:  light.setPosition(LIGHT_RED);    break;
            case BLUE_NECTAR: light.setPosition(LIGHT_BLUE);   break;
            default:          light.setPosition(LIGHT_OFF);    break;
        }

        telemetry.addData("Ball", ball);
        telemetry.addData("Distance (cm)", "%.2f", ballSensor.distanceCm);
        telemetry.addData("Hue / Sat", "%.0f / %.2f", ballSensor.hue, ballSensor.saturation);
        telemetry.addData("RGB", "%.3f %.3f %.3f", ballSensor.red, ballSensor.green, ballSensor.blue);
        telemetry.addData("Loop (ms)", "%.1f", loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.update();
    }

    @Override
    public void stop() {
        light.setPosition(LIGHT_OFF);
    }
}
