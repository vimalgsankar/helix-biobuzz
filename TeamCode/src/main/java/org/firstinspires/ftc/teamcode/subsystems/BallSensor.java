package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.broadcom.BroadcomColorSensor;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Tells which BIOBUZZ ball is in front of the REV Color Sensor V3: yellow POLLEN,
 * RED_NECTAR, BLUE_NECTAR, or NONE.
 *
 * How it decides:
 *   1. Distance: nothing within BALL_PRESENT_CM -> NONE (skips the color read, so it's faster).
 *   2. Color: correct the sensor's green tint (R/G/B scales), turn RGB into a hue (0-360 deg
 *      around the color wheel), and pick the ball whose hue is closest, within HUE_TOLERANCE.
 *      Washed-out (gray/white) readings -> NONE.
 *   3. Filter: {@link #update()} only accepts a new result once every reading has agreed
 *      for CONFIRM_MS (GAP_CONFIRM_MS for NONE), so flickers while balls move are ignored.
 *
 * Values are {@link Configurable}: tune live in Panels, then copy them back here.
 */
@Configurable
public class BallSensor {

    public enum Ball { POLLEN, RED_NECTAR, BLUE_NECTAR, NONE }

    // ---- Tuned values ----
    public static float GAIN = 2.0f;
    // Sensor reads green too strong; boost red and blue to match (auto-calibrated 2026-10-31)
    public static double RED_SCALE = 1.85;
    public static double GREEN_SCALE = 1.0;
    public static double BLUE_SCALE = 1.16;
    // A ball closer than this counts as present
    public static double BALL_PRESENT_CM = 4.0;
    // Below this saturation the reading is gray/white, not a ball
    public static double MIN_SATURATION = 0.25;

    // Expected hues (degrees), measured from the Competition Manual's ball photos
    public static double POLLEN_HUE = 46;
    public static double RED_HUE = 358;
    public static double BLUE_HUE = 225;
    public static double HUE_TOLERANCE = 30;

    // A ball must read steadily this long to count (filters color flickers between balls)
    public static double CONFIRM_MS = 50;
    // "No ball" must read steadily this long to count; longer, so a ball's holes
    // passing the sensor don't split one ball into two
    public static double GAP_CONFIRM_MS = 80;

    private final RevColorSensorV3 sensor;

    // Last raw reading, for telemetry
    public double distanceCm, red, green, blue, hue, saturation;
    public Ball raw = Ball.NONE;

    // Filtered result
    private Ball confirmed = Ball.NONE;
    private Ball candidate = Ball.NONE;
    private final ElapsedTime candidateTimer = new ElapsedTime();

    public BallSensor(HardwareMap hardwareMap) {
        sensor = hardwareMap.get(RevColorSensorV3.class, RobotConfig.COLOR_SENSOR);

        // The SDK default only measures every 100 ms; run the sensor as fast as it goes
        BroadcomColorSensor.Parameters params = sensor.getParameters().clone();
        params.lightSensorMeasRate = BroadcomColorSensor.LSMeasurementRate.R25ms;
        params.proximityMeasRate = BroadcomColorSensor.PSMeasurementRate.R6_25ms;
        sensor.initialize(params);
        sensor.setGain(GAIN);
    }

    /** Reads the sensor and returns the filtered ball. Call once per loop. */
    public Ball update() {
        raw = read();
        if (raw != candidate) {
            candidate = raw;
            candidateTimer.reset();
        }
        double needed = candidate == Ball.NONE ? GAP_CONFIRM_MS : CONFIRM_MS;
        if (candidate != confirmed && candidateTimer.milliseconds() >= needed) {
            confirmed = candidate;
        }
        return confirmed;
    }

    public Ball getBall() {
        return confirmed;
    }

    /** One unfiltered reading. Prefer {@link #update()}. */
    public Ball read() {
        distanceCm = sensor.getDistance(DistanceUnit.CM);
        if (distanceCm > BALL_PRESENT_CM) {
            red = green = blue = hue = saturation = 0;
            return Ball.NONE;
        }

        NormalizedRGBA c = sensor.getNormalizedColors();
        red = c.red * RED_SCALE;
        green = c.green * GREEN_SCALE;
        blue = c.blue * BLUE_SCALE;

        double max = Math.max(red, Math.max(green, blue));
        double min = Math.min(red, Math.min(green, blue));
        saturation = max <= 0 ? 0 : (max - min) / max;
        hue = hue(red, green, blue, max, min);

        if (saturation < MIN_SATURATION) {
            return Ball.NONE;
        }
        if (hueDistance(hue, POLLEN_HUE) <= HUE_TOLERANCE) {
            return Ball.POLLEN;
        }
        if (hueDistance(hue, RED_HUE) <= HUE_TOLERANCE) {
            return Ball.RED_NECTAR;
        }
        if (hueDistance(hue, BLUE_HUE) <= HUE_TOLERANCE) {
            return Ball.BLUE_NECTAR;
        }
        return Ball.NONE;
    }

    private static double hue(double r, double g, double b, double max, double min) {
        double d = max - min;
        if (d <= 0) {
            return 0;
        }
        double h;
        if (max == r) {
            h = 60 * ((g - b) / d);
        } else if (max == g) {
            h = 60 * ((b - r) / d + 2);
        } else {
            h = 60 * ((r - g) / d + 4);
        }
        return h < 0 ? h + 360 : h;
    }

    /** Degrees between two hues the short way around the circle (358 and 2 are 4 apart). */
    private static double hueDistance(double a, double b) {
        double d = Math.abs(a - b) % 360;
        return Math.min(d, 360 - d);
    }
}
