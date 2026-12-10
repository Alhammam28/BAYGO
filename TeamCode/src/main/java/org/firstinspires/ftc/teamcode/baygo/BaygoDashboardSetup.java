package org.firstinspires.ftc.teamcode.baygo;

import android.content.Context;

import com.baymax.baygo.dashboard.BaygoDashboard;
import com.baymax.baygo.dashboard.OpModeWatcher;
import com.baymax.baygo.season.biobuzz.BioBuzzFieldDrawing;
import com.qualcomm.ftccommon.FtcEventLoop;

import org.firstinspires.ftc.ftccommon.external.OnCreateEventLoop;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

/**
 * Starts the BAYGO Dashboard when the Robot Controller app starts. Connect a laptop or phone to the
 * robot Wi-Fi and open http://192.168.43.1:8099 (no OpMode needs to be running).
 * Saved values live in /sdcard/FIRST/baygo/tuning.properties.
 */
public final class BaygoDashboardSetup {
    /** Set to false to switch the dashboard off. */
    public static boolean ENABLED = true;

    private BaygoDashboardSetup() {
    }

    @OnCreateEventLoop
    public static void attach(Context context, final FtcEventLoop eventLoop) {
        if (!ENABLED) {
            return;
        }
        BaygoDashboard.tuning().setStorage(new File(AppUtil.FIRST_FOLDER, "baygo/tuning.properties"));
        BaygoConfig.registerTuning();
        BaygoDashboard.setField("BIOBUZZ", BioBuzzFieldDrawing.create());
        BaygoDashboard.setPlanner(BaygoConfig.planner());
        BaygoDashboard.setVisualizer(BaygoConfig.visualizer());
        OpModeWatcher.attach(eventLoop.getOpModeManager());
        // Network work must not run on the app's main thread.
        Thread starter = new Thread(new Runnable() {
            @Override
            public void run() {
                if (!BaygoDashboard.start()) {
                    BaygoDashboard.log("could not open port " + BaygoDashboard.DEFAULT_PORT);
                }
            }
        }, "BAYGO dashboard start");
        starter.setDaemon(true);
        starter.start();
    }
}
