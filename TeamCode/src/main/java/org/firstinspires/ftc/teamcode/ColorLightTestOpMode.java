package org.firstinspires.ftc.teamcode;

import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.BallSensor;
import org.firstinspires.ftc.teamcode.subsystems.BallSensor.Ball;

import java.util.ArrayList;
import java.util.List;

/**
 * Shows the ball the color sensor sees on the goBILDA RGB Indicator Light:
 * yellow = pollen, red = red nectar, blue = blue nectar, off = no ball.
 *
 * Also keeps a queue of every ball that passed, in order (oldest first).
 * A = clear the queue (Cross on Panels' virtual gamepad).
 *
 * Runs the port 0 motor (frontLeft) at full power the whole time.
 * Telemetry goes to the Driver Station and Panels (http://192.168.43.1:8001).
 */
@TeleOp(name = "Color Sensor + RGB Light Test")
public class ColorLightTestOpMode extends OpMode {

    // goBILDA RGB light is driven like a servo; these positions pick its color
    private static final double LIGHT_OFF = 0.0;
    private static final double LIGHT_RED = 0.277;
    private static final double LIGHT_YELLOW = 0.388;
    private static final double LIGHT_BLUE = 0.611;

    // Only the 10 most recent balls are kept; older ones drop off the front
    private static final int MAX_QUEUE = 10;

    private BallSensor ballSensor;
    private Servo light;
    private DcMotor port0Motor;
    private final ElapsedTime loopTimer = new ElapsedTime();

    private final List<Ball> queue = new ArrayList<>();
    private Ball lastBall = Ball.NONE;
    private boolean prevA = false;

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        ballSensor = new BallSensor(hardwareMap);
        light = hardwareMap.get(Servo.class, RobotConfig.RGB_LIGHT);
        light.setPosition(LIGHT_OFF);
        port0Motor = hardwareMap.get(DcMotor.class, RobotConfig.FRONT_LEFT);
        port0Motor.setPower(1.0);

        telemetry.addData("Status", "Initialized");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        port0Motor.setPower(1.0);
    }

    @Override
    public void loop() {
        port0Motor.setPower(1.0);

        Ball ball = ballSensor.update();

        // A new ball arrived: either after a gap, or right behind a different-colored one
        if (ball != lastBall && ball != Ball.NONE) {
            queue.add(ball);
            if (queue.size() > MAX_QUEUE) {
                queue.remove(0);
            }
        }
        lastBall = ball;

        Gamepad gp = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);
        if (gp.a && !prevA) {
            queue.clear();
        }
        prevA = gp.a;

        switch (ball) {
            case POLLEN:      light.setPosition(LIGHT_YELLOW); break;
            case RED_NECTAR:  light.setPosition(LIGHT_RED);    break;
            case BLUE_NECTAR: light.setPosition(LIGHT_BLUE);   break;
            default:          light.setPosition(LIGHT_OFF);    break;
        }

        telemetry.addData("Ball", ball);
        telemetry.addData("Queue (" + queue.size() + ")", queueText());
        telemetry.addData("Raw (unfiltered)", ballSensor.raw);
        telemetry.addData("Distance (cm)", "%.2f", ballSensor.distanceCm);
        telemetry.addData("Hue / Sat", "%.0f / %.2f", ballSensor.hue, ballSensor.saturation);
        telemetry.addData("RGB", "%.3f %.3f %.3f", ballSensor.red, ballSensor.green, ballSensor.blue);
        telemetry.addData("Loop (ms)", "%.1f", loopTimer.milliseconds());
        telemetry.addData("A", "clear queue");
        loopTimer.reset();
        telemetry.update();
    }

    @Override
    public void stop() {
        light.setPosition(LIGHT_OFF);
    }

    private String queueText() {
        if (queue.isEmpty()) {
            return "empty";
        }
        StringBuilder sb = new StringBuilder();
        for (Ball b : queue) {
            if (sb.length() > 0) {
                sb.append(" > ");
            }
            switch (b) {
                case POLLEN:      sb.append("YELLOW"); break;
                case RED_NECTAR:  sb.append("RED");    break;
                case BLUE_NECTAR: sb.append("BLUE");   break;
                default:          break;
            }
        }
        return sb.toString();
    }
}
