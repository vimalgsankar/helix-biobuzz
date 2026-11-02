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
 * should always run. This turns it on at full power as soon as ANY OpMode inits, without
 * editing each OpMode. The SDK still turns it off when an OpMode stops.
 *
 * Drive OpModes (TeleOp, autos, Pedro) also command frontLeft, so they'll override it.
 * Delete this file when the drive motor goes back on port 0.
 */
public final class AlwaysOnMotor implements OpModeManagerNotifier.Notifications {

    // Flip to -1.0 to run it the other way
    private static final double POWER = 1.0;

    private final OpModeManagerImpl opModeManager;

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
        turnOn(opMode);
    }

    @Override
    public void onOpModePreStart(OpMode opMode) {
        // Again at start, in case the SDK's per-OpMode hardware reset cleared it after pre-init
        turnOn(opMode);
    }

    private void turnOn(OpMode opMode) {
        // The idle "stop robot" OpMode runs when nothing is selected; leave it off then
        if (opMode instanceof OpModeManagerImpl.DefaultOpMode) {
            return;
        }
        try {
            DcMotor motor = opModeManager.getHardwareMap().get(DcMotor.class, RobotConfig.FRONT_LEFT);
            motor.setPower(POWER);
        } catch (RuntimeException e) {
            RobotLog.ww("AlwaysOnMotor", "Couldn't start %s: %s", RobotConfig.FRONT_LEFT, e.getMessage());
        }
    }

    @Override
    public void onOpModePostStop(OpMode opMode) {
    }
}
