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
 *   3. Filter ({@link #update()}):
 *      - A clean reading (saturation >= INSTANT_MIN_SATURATION and hue within
 *        INSTANT_HUE_TOLERANCE of a ball) counts immediately.
 *      - A borderline reading counts once CONFIRM_READINGS fresh sensor readings in a row agree.
 *      - "No ball" counts once it has lasted GAP_CONFIRM_MS (so a ball's holes don't split it in two).
 *
 * Speed vs. accuracy knobs, all {@link Configurable} (tune live in Panels, copy back here):
 *   faster:   lower CONFIRM_READINGS, widen INSTANT_*, lower GAP_CONFIRM_MS, LS_RESOLUTION_BITS = 13
 *   steadier: the opposite.
 * The SENSOR_* settings apply when the OpMode inits (restart it after changing them).
 */
@Configurable
public class BallSensor {

    public enum Ball { POLLEN, RED_NECTAR, BLUE_NECTAR, NONE }

    // ---- Color correction ----
    public static float GAIN = 2.0f;
    // Sensor reads green too strong; boost red and blue to match (auto-calibrated 2026-10-31)
    public static double RED_SCALE = 1.85;
    public static double GREEN_SCALE = 1.0;
    public static double BLUE_SCALE = 1.16;

    // ---- Detection ----
    // A ball closer than this counts as present
    public static double BALL_PRESENT_CM = 4.0;
    // Below this saturation the reading is gray/white, not a ball
    public static double MIN_SATURATION = 0.25;
    // Expected hues (degrees), measured from the Competition Manual's ball photos
    public static double POLLEN_HUE = 46;
    public static double RED_HUE = 358;
    public static double BLUE_HUE = 225;
    // How far from a ball's hue a reading can be and still count as that ball
    public static double HUE_TOLERANCE = 30;

    // ---- Filter ----
    // Readings this clean are trusted right away (set INSTANT_HUE_TOLERANCE = 0 to turn off)
    public static double INSTANT_HUE_TOLERANCE = 15;
    public static double INSTANT_MIN_SATURATION = 0.5;
    // Otherwise, this many fresh sensor readings in a row must agree (1 = no filter)
    public static int CONFIRM_READINGS = 2;
    // "No ball" must last this long before it counts
    public static double GAP_CONFIRM_MS = 80;

    // ---- Sensor hardware (applied at init) ----
    // Color measurement interval: 25, 50, 100, 200, 500, 1000, 2000 ms (SDK default 100)
    public static int SENSOR_COLOR_RATE_MS = 25;
    // Color integration (how long each reading averages light): 13 bits = ~3 ms (sharp, less
    // blur between balls, less precise), 16 = 25 ms (SDK default), 17 = 50, 18 = 100 ...
    // Must not be longer than SENSOR_COLOR_RATE_MS.
    public static int SENSOR_COLOR_RESOLUTION_BITS = 13;
    // Distance measurement interval: 6.25, 12.5, 25, 50, 100, 200, 400 ms (SDK default 100)
    public static double SENSOR_DISTANCE_RATE_MS = 6.25;

    private final RevColorSensorV3 sensor;

    // Last raw reading, for telemetry
    public double distanceCm, red, green, blue, hue, saturation;
    public Ball raw = Ball.NONE;
    public boolean rawConfident = false;
    // Fresh color readings per second actually coming from the sensor
    public double samplesPerSecond = 0;

    // Filter state
    private Ball confirmed = Ball.NONE;
    private Ball candidate = Ball.NONE;
    private int candidateReadings = 0;
    private final ElapsedTime candidateTimer = new ElapsedTime();
    private boolean freshSample = false;
    private float lastR = -1, lastG = -1, lastB = -1;
    private int samplesThisSecond = 0;
    private final ElapsedTime sampleRateTimer = new ElapsedTime();

    public BallSensor(HardwareMap hardwareMap) {
        sensor = hardwareMap.get(RevColorSensorV3.class, RobotConfig.COLOR_SENSOR);

        BroadcomColorSensor.Parameters params = sensor.getParameters().clone();
        params.lightSensorMeasRate = colorRate(SENSOR_COLOR_RATE_MS);
        params.proximityMeasRate = distanceRate(SENSOR_DISTANCE_RATE_MS);
        // The SDK keeps resolution as a static setting that initialize() reads
        BroadcomColorSensor.Parameters.lightSensorResolution = colorResolution(SENSOR_COLOR_RESOLUTION_BITS);
        // Keep normalized colors on a 0-1 scale at the chosen resolution
        params.colorSaturation = (1 << SENSOR_COLOR_RESOLUTION_BITS) - 1;
        sensor.initialize(params);
        sensor.setGain(GAIN);
    }

    /** Reads the sensor and returns the filtered ball. Call once per loop. */
    public Ball update() {
        raw = read();

        if (sampleRateTimer.seconds() >= 1.0) {
            samplesPerSecond = samplesThisSecond / sampleRateTimer.seconds();
            samplesThisSecond = 0;
            sampleRateTimer.reset();
        }

        if (raw != candidate) {
            candidate = raw;
            candidateReadings = 0;
            candidateTimer.reset();
        }
        if (freshSample) {
            candidateReadings++;
        }

        if (candidate != confirmed) {
            boolean accept;
            if (candidate == Ball.NONE) {
                accept = candidateTimer.milliseconds() >= GAP_CONFIRM_MS;
            } else {
                accept = rawConfident || candidateReadings >= CONFIRM_READINGS;
            }
            if (accept) {
                confirmed = candidate;
            }
        }
        return confirmed;
    }

    public Ball getBall() {
        return confirmed;
    }

    /** One unfiltered reading. Prefer {@link #update()}. */
    public Ball read() {
        freshSample = false;
        rawConfident = false;

        distanceCm = sensor.getDistance(DistanceUnit.CM);
        if (distanceCm > BALL_PRESENT_CM) {
            red = green = blue = hue = saturation = 0;
            return Ball.NONE;
        }

        sensor.setGain(GAIN); // software multiplier, so it's safe to apply every read (live tuning)
        NormalizedRGBA c = sensor.getNormalizedColors();
        // The sensor only makes a new reading every SENSOR_COLOR_RATE_MS; between those,
        // reads return the same numbers. Only new numbers count toward CONFIRM_READINGS.
        if (c.red != lastR || c.green != lastG || c.blue != lastB) {
            freshSample = true;
            samplesThisSecond++;
            lastR = c.red;
            lastG = c.green;
            lastB = c.blue;
        }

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

        Ball best = Ball.NONE;
        double bestErr = HUE_TOLERANCE;
        double[] hues = {POLLEN_HUE, RED_HUE, BLUE_HUE};
        Ball[] balls = {Ball.POLLEN, Ball.RED_NECTAR, Ball.BLUE_NECTAR};
        for (int i = 0; i < hues.length; i++) {
            double err = hueDistance(hue, hues[i]);
            if (err <= bestErr) {
                best = balls[i];
                bestErr = err;
            }
        }
        rawConfident = best != Ball.NONE
                && bestErr <= INSTANT_HUE_TOLERANCE
                && saturation >= INSTANT_MIN_SATURATION;
        return best;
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

    private static BroadcomColorSensor.LSMeasurementRate colorRate(int ms) {
        if (ms <= 25) return BroadcomColorSensor.LSMeasurementRate.R25ms;
        if (ms <= 50) return BroadcomColorSensor.LSMeasurementRate.R50ms;
        if (ms <= 100) return BroadcomColorSensor.LSMeasurementRate.R100ms;
        if (ms <= 200) return BroadcomColorSensor.LSMeasurementRate.R200ms;
        if (ms <= 500) return BroadcomColorSensor.LSMeasurementRate.R500ms;
        if (ms <= 1000) return BroadcomColorSensor.LSMeasurementRate.R1000ms;
        return BroadcomColorSensor.LSMeasurementRate.R2000ms_1;
    }

    private static BroadcomColorSensor.LSResolution colorResolution(int bits) {
        if (bits <= 13) return BroadcomColorSensor.LSResolution.R13BIT;
        if (bits <= 16) return BroadcomColorSensor.LSResolution.R16BIT;
        if (bits <= 17) return BroadcomColorSensor.LSResolution.R17BIT;
        if (bits <= 18) return BroadcomColorSensor.LSResolution.R18BIT;
        if (bits <= 19) return BroadcomColorSensor.LSResolution.R19BIT;
        return BroadcomColorSensor.LSResolution.R20BIT;
    }

    private static BroadcomColorSensor.PSMeasurementRate distanceRate(double ms) {
        if (ms <= 6.25) return BroadcomColorSensor.PSMeasurementRate.R6_25ms;
        if (ms <= 12.5) return BroadcomColorSensor.PSMeasurementRate.R12_5ms;
        if (ms <= 25) return BroadcomColorSensor.PSMeasurementRate.R25ms;
        if (ms <= 50) return BroadcomColorSensor.PSMeasurementRate.R50ms;
        if (ms <= 100) return BroadcomColorSensor.PSMeasurementRate.R100ms;
        if (ms <= 200) return BroadcomColorSensor.PSMeasurementRate.R200ms;
        return BroadcomColorSensor.PSMeasurementRate.R400ms;
    }
}
