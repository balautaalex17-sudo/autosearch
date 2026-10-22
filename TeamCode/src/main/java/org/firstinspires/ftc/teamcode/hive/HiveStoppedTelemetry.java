package org.firstinspires.ftc.teamcode.hive;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Replaces only the idle display. The SDK's DefaultOpMode still owns every safety operation. */
public final class HiveStoppedTelemetry implements OpModeManagerNotifier.Notifications {
    // SDK listeners are weak references, so keep this listener alive until the next installation.
    private static HiveStoppedTelemetry retained;
    private final OpModeManagerNotifier manager;
    private HiveDiagnostics saved;
    private Telemetry idleTelemetry;
    private Object action;

    private HiveStoppedTelemetry(OpModeManagerNotifier manager, HiveDiagnostics saved) {
        this.manager=manager;
        this.saved=saved;
    }

    /** Called after Hive hardware cleanup, before its OpMode thread returns. */
    public static synchronized void retain(OpModeManagerNotifier manager, HiveDiagnostics diagnostics) {
        if (retained!=null) {
            retained.clear();
            retained.manager.unregisterListener(retained);
        }
        retained=new HiveStoppedTelemetry(manager,diagnostics);
        manager.registerListener(retained);
    }

    @Override public void onOpModePreInit(OpMode opMode) {
        // Any new user OpMode clears the saved run, including another Hive run.
        if (!(opMode instanceof OpModeManagerImpl.DefaultOpMode)) clear();
    }

    @Override public void onOpModePreStart(OpMode opMode) {
        if (!(opMode instanceof OpModeManagerImpl.DefaultOpMode) || saved==null || action!=null) return;
        // PreInit is too early: SDK12 resets telemetry (including actions) during internalInit.
        idleTelemetry=opMode.telemetry;
        HiveDiagnostics snapshot=saved;
        Telemetry display=idleTelemetry;
        action=display.addAction(()->snapshot.renderSaved(display));
    }

    @Override public void onOpModePostStop(OpMode opMode) {
        if (opMode instanceof OpModeManagerImpl.DefaultOpMode) clear();
    }

    private void clear() {
        if (idleTelemetry!=null && action!=null) idleTelemetry.removeAction(action);
        idleTelemetry=null;
        action=null;
        saved=null;
    }
}
