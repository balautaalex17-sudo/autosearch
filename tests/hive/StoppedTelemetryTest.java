package com.qualcomm.robotcore.eventloop.opmode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.robocol.TelemetryMessage;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeServices;
import org.firstinspires.ftc.robotcore.internal.opmode.TelemetryInternal;
import org.firstinspires.ftc.teamcode.hive.*;
import org.firstinspires.ftc.teamcode.hive.tests.MockMotor;
import java.util.Collections;
import java.util.List;
import java.util.ArrayList;
import java.util.concurrent.atomic.AtomicInteger;

/** Real SDK12 DefaultOpMode and telemetry transmission, with disposable motors and no network. */
public final class StoppedTelemetryTest {
    static int checks;
    static void check(boolean ok,String message) { checks++; if(!ok)throw new AssertionError(message); }
    static class Manager implements OpModeManagerNotifier {
        Notifications listener;
        int registrations, removals;
        public OpMode registerListener(Notifications value) { listener=value; registrations++; return null; }
        public void unregisterListener(Notifications value) { check(listener==value,"Remove the previous listener"); listener=null; removals++; }
    }

    public static void main(String[] args) {
        for(int seconds:new int[]{5,10,20}) savedRun(seconds);
        System.out.println("StoppedTelemetryTest: "+checks+" checks passed with real SDK12 idle/telemetry code; no robot access");
    }
    static void savedRun(int seconds) {
        AtomicInteger cameraReads=new AtomicInteger();
        LimelightDetectionSource source=new LimelightDetectionSource(()->{cameraReads.incrementAndGet(); return null;});
        BallTracker tracker=new BallTracker(source);
        tracker.setAllowedClasses(0);
        MockMotor motor=new MockMotor();
        long[] time={1_000_000_000L};
        HiveDiagnostics diagnostics=new HiveDiagnostics(source,tracker,motor,motor,motor,motor,null,false,true,()->time[0]);
        source.refresh();
        diagnostics.beginRun();
        diagnostics.capture(null,"SEARCHING","Search: no confirmed target; rotate right");
        motor.targetPosition=123;
        time[0]+=2_000_000_000L;
        diagnostics.capture(null,"SEARCHING","Hold: confirming target on distinct frames");
        time[0]+=1_000_000_000L;
        diagnostics.capture(null,"CHASING","Approach: target beyond pickup range and inside drive angle");
        time[0]=(1+seconds)*1_000_000_000L;
        diagnostics.endRun();
        time[0]+=5_000_000_000L; // Cleanup does not belong in the timeline.
        diagnostics.stopped("Driver Station STOP");
        int reads=cameraReads.get();

        Manager manager=new Manager();
        HiveStoppedTelemetry.retain(manager,diagnostics);
        OpModeManagerImpl.DefaultOpMode idle=new OpModeManagerImpl.DefaultOpMode();
        List<String> packets=new ArrayList<>();
        idle.internalOpModeServices=new OpModeServices() {
            public void refreshUserTelemetry(TelemetryMessage packet,double interval) {
                packets.add(String.join("\n",packet.getDataStrings().values()));
            }
            public void requestOpModeStop(OpMode opMode) { throw new AssertionError("Display must not request an OpMode transition"); }
        };
        idle.hardwareMap=new HardwareMap(null,null) {
            @Override public <T> List<T> getAll(Class<? extends T> type) {
                return type==DcMotor.class || type==DcMotorSimple.class
                        ? Collections.singletonList(type.cast(motor)) : Collections.emptyList();
            }
        };
        // SDK12 resets actions AFTER PreInit. Install at PreStart so the action survives.
        manager.listener.onOpModePreInit(idle);
        ((TelemetryInternal)idle.telemetry).resetTelemetryForOpMode();
        motor.setPower(.25);
        idle.init();
        check(motor.power==0,"Unmodified SDK init still stops motors");
        manager.listener.onOpModePreStart(idle);
        manager.listener.onOpModePreStart(idle); // No duplicate display actions.
        idle.telemetry.setMsTransmissionInterval(-1);

        for(int repeat=0;repeat<5;repeat++) {
            int writes=motor.setPowerCalls;
            idle.loop(); // The real SDK writes Status: Robot is stopped and enforces safety.
            int afterSafety=motor.setPowerCalls;
            check(afterSafety>=writes && motor.power==0,"SDK stopped loop remains safe");
            idle.telemetry.update();
            String packet=packets.get(packets.size()-1);
            check(packet.contains("SAVED RUN") && packet.contains("full timeline"),"Saved timeline survives repeated SDK stopped messages");
            check(packet.contains("INIT to clear") && packet.contains("Driver Station STOP"),"Historical data and exact stop cause are labelled");
            check(!packet.contains("Robot is stopped"),"Generic stopped text cannot overwrite saved telemetry");
            for(int second=1;second<=seconds;second++)check(packet.contains("s="+second+" : "),"Every run second reaches the actual SDK telemetry packet");
            check(!packet.contains("s="+(seconds+1)+" : ")&&!packet.contains("partial"),"No extra second is invented at an exact finish");
            check(packet.contains("commands, not measured movement"),"Commands are not presented as physical proof");
            check(packet.equals(packets.get(0)),"The whole result stays fixed while the driver reads and scrolls");
            check(motor.setPowerCalls==afterSafety && cameraReads.get()==reads,"Telemetry action never writes motors or polls camera");
            motor.targetPosition+=500;
            time[0]+=2_000_000_000L;
        }
        check(packets.get(0).contains("s=1 : No confirmed yellow ball, rotate right")
                &&packets.get(0).contains("s=3 : Ball (colour unknown) candidate 0/3, stop and check")
                &&packets.get(0).contains("s=4 : Ball (colour unknown) seen, drive toward it"),"Timeline survives STOP without inventing a detected colour when no camera evidence was supplied");
        manager.listener.onOpModePostStop(idle);
        idle.telemetry.clearAll();
        idle.telemetry.addData("Status","Next screen");
        idle.telemetry.update();
        check(packets.get(packets.size()-1).equals("Status : Next screen"),"Leaving idle removes the saved display action");

        // Also handle a direct transition to another user OpMode, without passing through idle.
        HiveStoppedTelemetry.retain(manager,diagnostics);
        OpMode next=new OpMode() { public void init() {} public void loop() {} };
        manager.listener.onOpModePreInit(next);
        manager.listener.onOpModePreStart(idle);
        idle.telemetry.addData("Status","Another run");
        idle.telemetry.update();
        check(packets.get(packets.size()-1).equals("Status : Another run"),"INIT of any user mode clears old evidence");
        check(manager.registrations==2 && manager.removals==1,"Repeated runs replace the listener instead of accumulating it");
    }
}
