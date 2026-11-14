package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.Locale;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.ftc.ActiveOpMode;

/**
 * The two feeders that push stored game elements into the launcher flywheel.
 *
 * Hardware: two goBILDA Dual Mode servos (Speed version) set to continuous-rotation mode,
 * one on each side of the ball path. Because they face each other, they have to spin in
 * OPPOSITE directions to push the ball the same way, so the right feeder gets the negated
 * power. If a feeder fights the ball, flip its *_REVERSED flag in Panels (live), then copy
 * the value back here.
 *
 * CR servos have no encoder, so feeder rotations are ESTIMATED from commanded power x time
 * x {@link #FEEDER_REV_PER_SEC}. Calibrate that by marking a feeder wheel, running it at
 * full power for 10 s, and dividing the revolutions you counted by 10.
 */
@Configurable
public class Transfer implements Subsystem {
    // ---- Tunables ----
    public static double FEED_POWER = 1.0;
    public static double REVERSE_POWER = -0.5;

    /** Flip one of these if that feeder pushes the ball the wrong way. */
    // Both flipped 2026-11-04: feeding (Y / RB in TeleOp) spun the wrong way on the robot.
    public static boolean LEFT_FEEDER_REVERSED = true;
    public static boolean RIGHT_FEEDER_REVERSED = false; // mirrored mount: opposite of left

    /**
     * Free speed of one feeder at full power, revolutions/second. goBILDA rates the Speed servo
     * at 0.09 s/60 deg (~1.85 rev/s); measure yours (see class comment) for a better count.
     */
    public static double FEEDER_REV_PER_SEC = 1.85;
    /** Feeder revolutions it takes to push one ball through. Tune from a known number of shots. */
    public static double FEEDER_REVS_PER_BALL = 0.75;

    // Must come AFTER the tunables above (static initializers run top to bottom).
    @IgnoreConfigurable
    public static final Transfer INSTANCE = new Transfer();
    private Transfer() {}

    // Bare SDK CR servos, looked up from the CURRENT OpMode's hardware map (see bindHardware()).
    // NextFTC's CRServoEx caches both the device and the last power inside this singleton,
    // which outlives OpModes, so a write could be skipped; here every loop writes the power.
    private HardwareMap boundMap = null;
    private CRServo leftFeeder = null;
    private CRServo rightFeeder = null;
    private String hardwareError = null;

    private double power = 0.0;
    private long feedStartNanos = 0;
    private double forwardRevs = 0.0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    // ---- Commands ----
    public final Command feed = instant("Transfer.feed", () -> {
        feedStartNanos = System.nanoTime();
        power = FEED_POWER;
    }).requires(this);
    public final Command reverse = instant("Transfer.reverse", () -> power = REVERSE_POWER).requires(this);
    public final Command stop    = instant("Transfer.stop", () -> power = 0.0).requires(this);
    /** Feeding -> stop; anything else (stopped or reversing) -> feed. */
    public final Command toggle  = instant("Transfer.toggle", () -> {
        if (power > 0) {
            power = 0.0;
        } else {
            feedStartNanos = System.nanoTime();
            power = FEED_POWER;
        }
    }).requires(this);

    // ---- State ----
    public boolean isFeeding() {
        return power > 0;
    }

    /** Feeder power (positive = toward the flywheel), before the per-side direction flip. */
    public double getPower() {
        return power;
    }

    /** {@link System#nanoTime()} when {@link #feed} last started. */
    public long getFeedStartNanos() {
        return feedStartNanos;
    }

    /** Estimated feeder revolutions spent pushing toward the flywheel since the last reset. */
    public double getFeederRevolutions() {
        return forwardRevs;
    }

    /** Balls launched, estimated from feeder revolutions alone. */
    public int getEstimatedBallsFed() {
        return FEEDER_REVS_PER_BALL > 0 ? (int) Math.floor(forwardRevs / FEEDER_REVS_PER_BALL) : 0;
    }

    public void resetFeedCount() {
        forwardRevs = 0.0;
        loopTimer.reset();
    }

    // ---- Diagnostics ----
    /** Null if both feeders were found, otherwise why not. */
    public String getHardwareError() {
        return hardwareError;
    }

    /** One-line readback of what the SDK says a feeder is set to, plus its port. */
    public String describeFeeder(boolean left) {
        CRServo s = left ? leftFeeder : rightFeeder;
        if (s == null) return "NOT FOUND";
        return String.format(Locale.US, "power %.2f, port %d, %s, pwm %s",
                s.getPower(), s.getPortNumber(), s.getDirection(),
                s.getController().getPwmStatus());
    }

    private void bindHardware() {
        HardwareMap map = ActiveOpMode.hardwareMap();
        if (map == boundMap) return;
        boundMap = map;
        leftFeeder = null;
        rightFeeder = null;
        hardwareError = null;
        try {
            leftFeeder = map.get(CRServo.class, RobotConfig.LEFT_FEEDER);
        } catch (RuntimeException e) {
            hardwareError = "left: " + e.getMessage();
        }
        try {
            rightFeeder = map.get(CRServo.class, RobotConfig.RIGHT_FEEDER);
        } catch (RuntimeException e) {
            hardwareError = (hardwareError == null ? "" : hardwareError + " | ")
                    + "right: " + e.getMessage();
        }
        for (CRServo s : new CRServo[]{leftFeeder, rightFeeder}) {
            if (s == null) continue;
            s.setDirection(DcMotorSimple.Direction.FORWARD); // direction handled by *_REVERSED
            s.getController().pwmEnable();
        }
    }

    @Override
    public void periodic() {
        bindHardware();

        double dt = loopTimer.seconds();
        loopTimer.reset();
        // Ignore huge gaps (e.g. first loop after init) so they don't inflate the estimate.
        if (power > 0 && dt < 0.25) {
            forwardRevs += power * FEEDER_REV_PER_SEC * dt;
        }

        if (leftFeeder != null) leftFeeder.setPower(LEFT_FEEDER_REVERSED ? -power : power);
        if (rightFeeder != null) rightFeeder.setPower(RIGHT_FEEDER_REVERSED ? -power : power);
    }
}
