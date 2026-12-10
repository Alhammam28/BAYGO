package com.baymax.baygo.dashboard;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Tells the dashboard which OpMode runs and when it starts and stops. */
public final class OpModeWatcher implements OpModeManagerNotifier.Notifications {
    private static final OpModeWatcher INSTANCE = new OpModeWatcher();

    private OpModeWatcher() {
    }

    /** Call with the event loop's OpMode manager (BaygoDashboardSetup does it). */
    public static void attach(OpModeManagerNotifier manager) {
        if (manager != null) {
            OpMode current = manager.registerListener(INSTANCE);
            if (current != null) {
                BaygoDashboard.opModeChanged(nameOf(current), "RUNNING");
            }
        }
    }

    @Override
    public void onOpModePreInit(OpMode opMode) {
        BaygoDashboard.opModeChanged(nameOf(opMode), "INIT");
    }

    @Override
    public void onOpModePreStart(OpMode opMode) {
        BaygoDashboard.opModeChanged(nameOf(opMode), "RUNNING");
    }

    @Override
    public void onOpModePostStop(OpMode opMode) {
        BaygoDashboard.opModeChanged(nameOf(opMode), "STOPPED");
    }

    /** The name the Driver Station shows; empty for the SDK's idle OpMode. */
    static String nameOf(OpMode opMode) {
        Class<?> type = opMode.getClass();
        if (type.getSimpleName().equals("DefaultOpMode")) {
            return "";
        }
        TeleOp teleOp = type.getAnnotation(TeleOp.class);
        if (teleOp != null && !teleOp.name().isEmpty()) {
            return teleOp.name();
        }
        Autonomous autonomous = type.getAnnotation(Autonomous.class);
        if (autonomous != null && !autonomous.name().isEmpty()) {
            return autonomous.name();
        }
        return type.getSimpleName();
    }
}
