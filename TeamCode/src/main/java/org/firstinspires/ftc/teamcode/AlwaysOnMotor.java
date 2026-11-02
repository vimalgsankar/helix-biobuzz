package org.firstinspires.ftc.teamcode;

import android.content.Context;

import com.qualcomm.ftccommon.FtcEventLoop;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * TEMPORARY: port 0 ("frontLeft" in the hub config) has a non-drive device plugged in that
 * should always run. While ANY OpMode is initialized or running, this keeps it at full power
 * (re-applied every REFRESH_MS, since the SDK resets motors around init/start).
 * It stops when the OpMode stops.
 *
 * Drive OpModes (TeleOp, autos, Pedro) also command frontLeft, so the two will fight there.
 * Delete this file when the drive motor goes back on port 0.
 */
public final class AlwaysOnMotor implements OpModeManagerNotifier.Notifications {

    // Flip to -1.0 to run it the other way
    private static final double POWER = 1.0;
    private static final long REFRESH_MS = 50;

    private final OpModeManagerImpl opModeManager;
    private volatile Thread runner;

    private AlwaysOnMotor(OpModeManagerImpl opModeManager) {
        this.opModeManager = opModeManager;
    }

    @OnCreateEventLoop
    public static void attach(Context context, FtcEventLoop eventLoop) {
        OpModeManagerImpl manager = eventLoop.getOpModeManager();
        manager.registerListener(new AlwaysOnMotor(manager));
    }

    @Override
    public void onOpModePreInit(OpMode opMode) {
        // The idle "stop robot" OpMode runs when nothing is selected; leave it off then
        if (opMode instanceof OpModeManagerImpl.DefaultOpMode) {
            return;
        }
        stopRunner();
        Thread t = new Thread(this::keepOn, "AlwaysOnMotor");
        t.setDaemon(true);
        runner = t;
        t.start();
    }

    @Override
    public void onOpModePreStart(OpMode opMode) {
    }

    @Override
    public void onOpModePostStop(OpMode opMode) {
        stopRunner();
    }

    private void keepOn() {
        Thread self = Thread.currentThread();
        DcMotor motor = null;
        while (runner == self) {
            try {
                if (motor == null) {
                    motor = opModeManager.getHardwareMap().get(DcMotor.class, RobotConfig.FRONT_LEFT);
                }
                motor.setPower(POWER);
            } catch (RuntimeException e) {
                RobotLog.ww("AlwaysOnMotor", "Couldn't run %s: %s", RobotConfig.FRONT_LEFT, e.getMessage());
            }
            try {
                Thread.sleep(REFRESH_MS);
            } catch (InterruptedException e) {
                return;
            }
        }
    }

    private void stopRunner() {
        Thread t = runner;
        runner = null;
        if (t != null) {
            t.interrupt();
            try {
                t.join(200);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
    }
}
