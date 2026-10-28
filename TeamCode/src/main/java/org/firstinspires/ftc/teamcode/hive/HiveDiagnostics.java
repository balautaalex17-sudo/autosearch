package org.firstinspires.ftc.teamcode.hive;

import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import java.util.ArrayDeque;
import java.util.Deque;
import java.util.Locale;
import java.util.function.LongSupplier;

/** Observes existing decisions. Page changes, warnings and logging never command hardware. */
public final class HiveDiagnostics {
    public static final String BUILD_LABEL = "Hive v16 saved target 2026-10-28";
    private static final long PAGE_NS = 2_000_000_000L;
    private static final String[] PAGES = {"SUMMARY", "CAMERA", "DRIVE", "HISTORY"};
    private final LimelightDetectionSource source;
    private final BallTracker tracker;
    private final DcMotor[] motors;
    private final DcMotor intake;
    private final boolean sensor, estimated;
    private final LongSupplier clock;
    private final long started;
    private DriveTravel travel = new DriveTravel(Double.NaN);
    private final RunTimeline timeline=new RunTimeline();
    private Integer lastTargetClass, lastCandidateClass;
    private long pageSince;
    private boolean travelRunning;
    private boolean followVisibleTarget;
    private boolean coordinateTracking;
    private boolean cameraIndependent;
    private final Deque<String> history = new ArrayDeque<>();
    private final String[] motorDetails = new String[4];
    private final Integer[] previousTicks = new Integer[4];
    private long lastSample = Long.MIN_VALUE, lastCapture, lastLog = Long.MIN_VALUE;
    private long progressAt, progressFrame;
    private int progressClass = -1, page, goal = 1;
    private double progressRange;
    private boolean leftWas, rightWas, stopped, rangeWarning;
    private String eventKey = "", loggedKey = "", stopReason = "";
    private String powers = "+0.00 / +0.00 / +0.00 / +0.00", intakePower = "+0.00";
    private String action = "Not started";
    private Frame current;

    public HiveDiagnostics(LimelightDetectionSource source, BallTracker tracker, DcMotor lf, DcMotor rf,
                           DcMotor lb, DcMotor rb, DcMotor intake, boolean sensor, boolean estimated) {
        this(source, tracker, lf, rf, lb, rb, intake, sensor, estimated, System::nanoTime);
    }

    // Injectable monotonic clock keeps timing tests deterministic and disconnected from the robot.
    public HiveDiagnostics(LimelightDetectionSource source, BallTracker tracker, DcMotor lf, DcMotor rf,
                           DcMotor lb, DcMotor rb, DcMotor intake, boolean sensor, boolean estimated,
                           LongSupplier clock) {
        this.source=source; this.tracker=tracker; motors=new DcMotor[]{lf,rf,lb,rb};
        this.intake=intake; this.sensor=sensor; this.estimated=estimated; this.clock=clock;
        started=clock.getAsLong();
        pageSince=started;
    }

    public void setGoal(int goal) { this.goal=goal; }
    public void setFollowVisibleTarget(boolean enabled) { followVisibleTarget=enabled; }
    public void setCoordinateTracking(boolean enabled) { coordinateTracking=enabled; }

    public void setTravelScale(double cmPerTick) { travel=new DriveTravel(cmPerTick); }

    public void beginRun() {
        travel.begin(); travelRunning=true;
        page=0; pageSince=clock.getAsLong();
        timeline.begin(pageSince);
        lastTargetClass=null;
        lastCandidateClass=null;
        sampleMotors(pageSince,true);
    }

    /** Freeze at the end of control, excluding hardware cleanup and time spent reading results. */
    public void endRun() { timeline.finish(clock.getAsLong()); }

    public void navigate(boolean left, boolean right) {
        if (left && !leftWas) { page=(page+PAGES.length-1)%PAGES.length; pageSince=clock.getAsLong(); }
        if (right && !rightWas) { page=(page+1)%PAGES.length; pageSince=clock.getAsLong(); }
        leftWas=left; rightWas=right;
    }

    /** Capture once after control; rendering and logging reuse this evidence. */
    public void capture(BallChaseController controller, String phase, String reason) {
        capture(controller,phase,reason,0,0,0);
    }

    public void capturePlanner(BallChaseFollower planner) {
        capture(null,"PINPOINT "+planner.getState(),"Pinpoint planner owns motion; inspect wheel powers",
                planner.getPickups(),planner.getConfirmedPickups(),planner.getFailedPickups());
    }

    private void capture(BallChaseController controller, String phase, String reason, int attempts, int confirmed, int failed) {
        long now=clock.getAsLong();
        double loopMs=lastCapture==0 ? 0 : (now-lastCapture)/1e6;
        lastCapture=now;
        sampleMotors(now, false);
        BallTracker.Sighting target=tracker.getLast();
        LimelightDetectionSource.Diagnostics camera=source.diagnostics();
        double forward=controller==null ? 0 : controller.getCommandedForward();
        if (controller!=null) {
            followVisibleTarget=controller.followsVisibleTarget();
            coordinateTracking=controller.tracksCoordinates();
            cameraIndependent=controller.hasSavedDestination();
            phase=controller.getState().name();
            reason=controller.getDecisionReason();
        }
        updateProgress(now, !followVisibleTarget && camera.healthy && controller!=null && forward>0, target);
        int allowed=0, low=0;
        String candidate="none";
        for (BallTracker.RawDet d : source.latest()) {
            if (!tracker.isAllowed(d.classId)) continue;
            if (d.confidence < tracker.getMinimumConfidence()) { low++; continue; }
            allowed++;
            if (allowed==1) candidate=fmt("cls=%d conf=%.2f tx=%+.1f ty=%+.1f deg",
                    d.classId,d.confidence,d.txDeg,d.tyDeg);
        }
        String targetDescription = coordinateTracking ? controller==null ? "Waiting for coordinate target"
                : controller.getCoordinateTarget() : describeTarget(target);
        current=new Frame(phase, reason, targetDescription, camera, loopMs,
                phase.startsWith("PINPOINT") ? "Planner command; see wheel powers" : fmt("fwd=%+.2f strafe=%+.2f turn=%+.2f", forward,
                    controller==null?0:controller.getCommandedStrafe(), controller==null?0:controller.getCommandedTurn()),
                tracker.getConfirmStreak(), tracker.getConfirmationFrames(), allowed, low, candidate,
                controller==null?attempts:controller.getPickups(), controller==null?confirmed:controller.getConfirmedPickups(),
                controller==null?failed:controller.getFailedPickups(), controller==null?"none":controller.getLastMovement(),
                controller==null?"none":controller.getLastMovingWheels(), controller==null?"none":controller.getTargetAtLastMovement(),
                rangeWarning);
        String key=phase+"|"+reason+"|"+camera.status;
        if (!key.equals(eventKey)) { addEvent(phase+": "+reason); eventKey=key; }
        // Keep the approached ball's colour during intake dwell, even after its lock clears.
        if(tracker.getConfirmClass()!=null) lastCandidateClass=tracker.getConfirmClass();
        if(reason.startsWith("Search:")) { lastTargetClass=null; lastCandidateClass=null; }
        else if(coordinateTracking) {
            if(controller!=null && controller.getCoordinateClass()!=null) lastTargetClass=controller.getCoordinateClass();
        } else if(target!=null && !reason.startsWith("Pickup: wheels")) lastTargetClass=target.classId;
        action=simpleAction(controller,reason);
        timeline.record(now,action);
    }

    private void updateProgress(long now, boolean advancing, BallTracker.Sighting target) {
        if (!advancing || target==null || target.predicted || !Double.isFinite(target.distIn)) {
            progressClass=-1; rangeWarning=false; return;
        }
        double cm=target.distIn*2.54;
        if (progressClass!=target.classId || cm<progressRange-3) {
            progressClass=target.classId; progressRange=cm; progressAt=now;
            progressFrame=tracker.getFrame(); rangeWarning=false;
        } else if (tracker.getFrame()!=progressFrame && now-progressAt>=1_500_000_000L) {
            rangeWarning=true;
        }
    }

    /** Called only after the robot's cleanup. Keeps the preceding decision and camera evidence. */
    public void stopped(String reason) {
        endRun();
        stopped=true; stopReason=reason;
        sampleMotors(clock.getAsLong(), true);
        travelRunning=false;
        page=0; pageSince=clock.getAsLong();
        addEvent("STOP: "+reason);
    }

    private void sampleMotors(long now, boolean force) {
        powers=fmt("%+.2f / %+.2f / %+.2f / %+.2f", motors[0].getPower(),motors[1].getPower(),
                motors[2].getPower(),motors[3].getPower());
        intakePower=fmt("%+.2f", intake==null?0:intake.getPower());
        if (!force && lastSample!=Long.MIN_VALUE && now-lastSample<250_000_000L) return;
        long elapsed=lastSample==Long.MIN_VALUE ? 0 : (now-lastSample)/1_000_000;
        lastSample=now;
        int[] positions=new int[4];
        boolean complete=true;
        for (int i=0;i<motors.length;i++) {
            String ticks;
            try {
                int position=motors[i].getCurrentPosition();
                positions[i]=position;
                ticks=previousTicks[i]==null ? "ticks="+position : fmt("ticks=%d d=%+d/%dms",position,position-previousTicks[i],elapsed);
                previousTicks[i]=position;
            } catch (RuntimeException unavailable) { ticks="encoder unavailable"; previousTicks[i]=null; complete=false; }
            try {
                motorDetails[i]=motors[i].getDirection()+" "+motors[i].getMode()+" "+ticks;
            } catch (RuntimeException unavailable) { motorDetails[i]="config unavailable; "+ticks; }
        }
        if(travelRunning) {
            if(complete) travel.sample(positions); else travel.missing();
        }
    }

    private void addEvent(String event) {
        while(history.size()>=4) history.removeFirst();
        history.addLast(fmt("%.1fs %s",(clock.getAsLong()-started)/1e9,event));
    }

    public void render(Telemetry t) {
        render(t, false);
    }

    /** Runs inside the SDK stopped-mode telemetry action; reads saved evidence only. */
    public void renderSaved(Telemetry t) {
        if (stopped) render(t, true);
    }

    private void render(Telemetry t, boolean saved) {
        if (stopped) { renderTimeline(t,saved); return; }
        if (current==null) return;
        long now=clock.getAsLong();
        long steps=(now-pageSince)/PAGE_NS;
        if(steps>0) { page=(int)((page+steps)%PAGES.length); pageSince+=steps*PAGE_NS; }
        // clearAll() would delete the SDK telemetry action currently rendering these pages.
        if (saved) t.clear(); else t.clearAll();
        t.addData("Build", BUILD_LABEL);
        t.addData("View", (saved?"SAVED RUN | ":"")+(page+1)+"/4 "+PAGES[page]+" | auto 2s | phone "+(saved?"INIT to clear":stopped?"STOP to exit":"INIT".equals(current.phase)?"START to run":"STOP to halt"));
        t.addData("State",current.phase+" | "+action);
        t.addData("Travel since START",travel.describe());
        switch(page) {
            case 0:
                t.addData("Decision"+(stopped?" before cleanup":""), (stopped?current.phase+" | ":"")+current.reason);
                t.addData(coordinateTracking?"Estimated target":followVisibleTarget?"Target (deg)":"Target (cm / deg)",current.target);
                t.addData("Wheel power LF/RF/LB/RB",powers+" | intake="+intakePower);
                t.addData("Camera"+(stopped?" at stop":""),cameraSummary());
                if(coordinateTracking) t.addData("Drive mode","Find once, save position, drive, stop; intake off");
                else if(followVisibleTarget) t.addData("Drive mode","Search, then follow visible ball; stop on loss; intake off");
                else t.addData("Attempts / sensor / failed",fmt("%d/%d / %d / %d%s",current.attempts,goal,
                        current.confirmed,current.failed,sensor?"":" | NO SENSOR: unverified"));
                t.addData("Check",hint());
                if(coordinateTracking) t.addData("Timing / geometry",fmt("loop %.0fms | ESTIMATES tilt=%.1fdeg ball=%.2fcm offset=%.1f/%.1fcm stop=%.1fcm",
                        current.loopMs,HiveConfig.CAM_PITCH_DEG,HiveConfig.BALL_H*2.54,
                        HiveConfig.CAM_X_OFFSET*2.54,HiveConfig.CAM_Y_OFFSET*2.54,HiveConfig.COORD_STOP_RANGE_IN*2.54));
                else if(followVisibleTarget) t.addData("Timing",fmt("loop %.0fms | distance not used",current.loopMs));
                else t.addData("Timing / geometry",fmt("loop %.0fms | %s | H=%.1fcm tilt=%.1fdeg ball=%.2fcm stop=%.2fcm",current.loopMs,
                        estimated?"ESTIMATED range":"measured geometry",HiveConfig.CAM_H*2.54,HiveConfig.CAM_PITCH_DEG,
                        HiveConfig.BALL_H*2.54,HiveConfig.STOP_DIST*2.54));
                break;
            case 1:
                t.addData("Camera"+(stopped?" at stop":""),cameraSummary());
                t.addData("Pipeline",fmt("%s expected=%d | %s | v=%s",number(current.camera.pipeline),
                        HiveConfig.LIMELIGHT_PIPELINE,current.camera.type,number(current.camera.valid)));
                t.addData("Frame evidence",fmt("ts=%s | distinct=%d | unchanged=%dms",number(current.camera.timestamp),
                        current.camera.distinctFrames,current.camera.unchangedMs));
                t.addData("Rows / parsed / malformed",fmt("%d / %d / %d",current.camera.rows,current.camera.parsed,current.camera.rejected));
                t.addData("Colour / confidence gate",fmt("classes=%s | >=%.2f | pass=%d low=%d",tracker.getAllowedClasses(),
                        tracker.getMinimumConfidence(),current.allowed,current.low));
                if(current.required<=1) t.addData("Detection rule","One valid frame accepts a ball");
                else t.addData("Confirmation / candidate",fmt("%d/%d distinct frames | %s",current.streak,current.required,current.candidate));
                t.addData("Selected target",current.target);
                break;
            case 2:
                t.addData(stopped?"Body request before cleanup":"Body power request",current.body);
                String[] names={HiveConfig.MOTOR_LEFT_FRONT,HiveConfig.MOTOR_RIGHT_FRONT,HiveConfig.MOTOR_LEFT_BACK,HiveConfig.MOTOR_RIGHT_BACK};
                String[] values=powers.split(" / ");
                for(int i=0;i<4;i++) t.addData(names[i],values[i]+" | "+motorDetails[i]);
                t.addData("Intake / encoder note",intakePower+" | d=tick change; counts do not prove floor travel");
                t.addData("Check",hint());
                break;
            default:
                t.addData("last movement",current.lastMovement);
                t.addData("last moving wheels LF/RF/LB/RB",current.lastWheels);
                t.addData("target at last movement",current.lastTarget);
                int n=0; for(String event:history) t.addData("Event "+(++n),event);
        }
    }

    private void renderTimeline(Telemetry t,boolean saved) {
        // clearAll removes SDK actions, so the saved STOP callback must only clear data.
        if(saved) t.clear(); else t.clearAll();
        t.addData("Build",BUILD_LABEL);
        t.addData("View","SAVED RUN | full timeline | scroll | "+(saved?"INIT to clear":"phone STOP to exit"));
        t.addData("Stopped",stopReason);
        if(!timeline.hasStarted()) {
            t.addData("Run","No run started");
            return;
        }
        java.util.List<String> rows=timeline.rows();
        t.addData("Run",fmt("%.2fs | commands, not measured movement",timeline.durationSeconds()));
        if(rows.isEmpty()) t.addData("Timeline","Stopped immediately; no elapsed run time");
        for(int i=0;i<rows.size();i++) {
            String label="s="+(i+1);
            if(i==rows.size()-1 && timeline.lastSecondPartial()) label+=" (partial)";
            t.addData(label,rows.get(i));
        }
    }

    private String simpleAction(BallChaseController controller,String reason) {
        String ball=ballName(lastTargetClass);
        if(reason.startsWith("Coordinate:")) {
            return ball+" position saved"+(controller!=null && controller.getCommandedForward()>0
                    ?", drive forward to it":", turn toward it");
        }
        if(reason.equals("Estimated target reached")) return ball+" estimated position reached, stop";
        if(reason.startsWith("Search:")) return noBallAction("rotate right");
        if(reason.startsWith("Hold: no visible ball")) return noBallAction("stop and wait");
        if(reason.startsWith("Hold: ball lost")) return ball+" lost, stop and wait";
        if(reason.startsWith("Hold: confirming")) return ballName(tracker.getConfirmClass())+" candidate "+confirmationCount(tracker.getConfirmStreak())+", stop and check";
        if(reason.startsWith("Hold: candidate briefly lost")) return ballName(lastCandidateClass)+" candidate lost, count reset "+confirmationCount(0)+", stay stopped and recheck";
        if(reason.startsWith("Approach:")) return confirmedBall()+", drive toward it";
        if(reason.startsWith("Turn only: predicted")) return ball+" lost briefly, "+lostCount()+"turn toward last position";
        if(reason.startsWith("Turn only:")) {
            double turn=controller==null?0:controller.getCommandedTurn();
            return confirmedBall()+(turn>0?", turn right":turn<0?", turn left":", hold position");
        }
        if(reason.startsWith("Hold: predicted")) return ball+" lost, "+lostCount()+"stop and wait";
        if(reason.startsWith("Hold: invalid")) return ball+" range invalid, stop";
        if(reason.startsWith("Coast:")) return ball+" lost nearby, "+lostCount()+"move forward briefly";
        if(reason.startsWith("Pickup: wheels")) return ball+": stop wheels, run intake (pickup attempt)";
        if(reason.startsWith("Pickup:")) return (tracker.getLast()!=null&&!tracker.getLast().predicted?confirmedBall():ball)+": stop wheels for pickup attempt";
        if("Camera fault".equals(reason)) return "Camera fault, stop"+(tracker.getConfirmationFrames()>1?"; count reset "+confirmationCount(0):"");
        if("Hunt time limit reached".equals(reason)) return "Time limit, stop";
        if("Search sweep finished without a target".equals(reason)) return "No ball found, finish search";
        if("Pickup attempt goal reached".equals(reason)) return ball+": pickup attempt finished, stop";
        if("Invalid camera / pickup geometry".equals(reason)) return "Invalid calibration, stop";
        return reason;
    }

    private String noBallAction(String movement) {
        java.util.List<String> colours=new java.util.ArrayList<>();
        for(int id:new java.util.TreeSet<>(tracker.getAllowedClasses())) colours.add(colourName(id).toLowerCase(Locale.US));
        return "No "+(colours.isEmpty()?"":String.join("/",colours)+" ")+"ball detected, "+movement;
    }

    private String confirmationCount(int count) {
        return count+"/"+Math.max(1,tracker.getConfirmationFrames());
    }

    private String confirmedBall() {
        String ball=ballName(lastTargetClass);
        BallTracker.Sighting target=tracker.getLast();
        if(target==null || target.predicted || !tracker.hasConfirmedTarget()) return ball+" seen";
        int required=Math.max(1,tracker.getConfirmationFrames());
        if(required==1) return ball+" detected";
        // A brief loss can retain the old lock; reacquisition is not three new observations.
        if(required>1 && tracker.getConfirmStreak()<required) return ball+" reacquired, confirmed lock retained";
        return ball+" confirmed "+confirmationCount(required);
    }

    private String lostCount() {
        if(tracker.getConfirmationFrames()<=1) return "";
        int count=tracker.getConfirmStreak();
        return (count==0?"count reset "+confirmationCount(0):"last confirmation "+confirmationCount(count))+", ";
    }

    private static String ballName(Integer classId) {
        return classId==null?"Ball (colour unknown)":colourName(classId)+" ball";
    }

    private static String colourName(int classId) {
        if(classId==HiveConfig.CLASS_YELLOW_NEUTRAL) return "Yellow";
        if(classId==HiveConfig.CLASS_RED) return "Red";
        if(classId==HiveConfig.CLASS_BLUE) return "Blue";
        return "Unknown colour";
    }

    private String cameraSummary() {
        if (cameraIndependent) return "Acquisition snapshot only; camera no longer required | age="+current.camera.ageMs+"ms";
        return current.camera.status+" | age="+current.camera.ageMs+"ms (max "+HiveConfig.MAX_STALENESS_MS+")";
    }

    private String hint() {
        if (cameraIndependent) return "Driving to saved ESTIMATE using Pinpoint. Camera loss cannot erase it. STOP/B still work.";
        if (!current.camera.healthy) return "Camera gate: "+current.camera.status+". See CAMERA page.";
        if (coordinateTracking) return "One frame at "+fmt("%.0f%%",tracker.getMinimumConfidence()*100)
                +" saves destination. Estimated geometry; unverified Pinpoint calibration.";
        if (followVisibleTarget) return "Search for first ball, then follow; stop on loss. No distance-based arrival stop.";
        if (current.rangeWarning) return "Range not falling for 1.5s: check target, tilt, wheel travel. Advisory only.";
        if (current.loopMs>HiveConfig.MAX_STALENESS_MS) return "Slow control loop. Compare camera age and Robot Controller logs.";
        if (current.streak>0 && current.streak<current.required) return "Holding for distinct camera frames; repeats cannot confirm a target.";
        if (current.reason.startsWith("Search:")) return "Turn requested: left + / right -. If it drives straight, check wheel mapping with wheels raised.";
        if ("CHASING".equals(current.phase)) return "Forward needs range>"+fmt("%.1fcm",HiveConfig.STOP_DIST*2.54)
                +" and |tx|<"+HiveConfig.DRIVE_MIN_TX+"deg. Check CAMERA target.";
        return estimated?"Range uses estimated tilt/ball height. Measure before trusting pickup distance.":"Compare decision, camera target and actual wheel motion.";
    }

    /** At most one periodic log per second, or four changed-decision logs per second. */
    public String pollLog(boolean force) {
        if(current==null) return null;
        long now=clock.getAsLong();
        String key=(stopped?stopReason:current.phase+current.reason)+current.camera.status;
        if(!force && lastLog!=Long.MIN_VALUE && now-lastLog<1_000_000_000L
                && (key.equals(loggedKey)||now-lastLog<250_000_000L)) return null;
        lastLog=now; loggedKey=key;
        return BUILD_LABEL+" | "+(stopped?"STOP="+stopReason:current.phase)+" | "+current.reason
                +" | "+current.body+" | wheels="+powers+" intake="+intakePower+" | "+current.target
                +" | "+cameraSummary()+" | pipeline="+number(current.camera.pipeline)+" type="+current.camera.type
                +" ts="+number(current.camera.timestamp)+" distinct="+current.camera.distinctFrames
                +" rows/parsed/bad="+current.camera.rows+"/"+current.camera.parsed+"/"+current.camera.rejected
                +" confirm="+current.streak+"/"+current.required+" allowed/low="+current.allowed+"/"+current.low
                +" attempts/sensor/failed="+current.attempts+"/"+current.confirmed+"/"+current.failed
                +" estimated="+estimated+" loopMs="+fmt("%.0f",current.loopMs)
                +" | travel="+travel.describe()
                +fmt(" geometry=height:%.1fcm,pitch:%.1fdeg,ball:%.2fcm,stop:%.2fcm budget:%.1fs",
                        HiveConfig.CAM_H*2.54,HiveConfig.CAM_PITCH_DEG,HiveConfig.BALL_H*2.54,HiveConfig.STOP_DIST*2.54,HiveConfig.HUNT_BUDGET_SEC)
                +" | lastMove="+current.lastMovement+" lastWheels="+current.lastWheels+" lastTarget="+current.lastTarget
                +" | motors="+java.util.Arrays.toString(motorDetails)+" | check="+hint();
    }

    private String describeTarget(BallTracker.Sighting s) {
        if(followVisibleTarget) return s==null?"none":fmt("%s cls=%d conf=%.2f tx=%+.1f ty=%+.1f",
                s.predicted?"LOST (remembered)":"REAL",s.classId,s.confidence,s.txDeg,s.tyDeg);
        return s==null?"none":fmt("%s cls=%d conf=%.2f tx=%+.1f ty=%+.1f range=%.1fcm",
                s.predicted?"PREDICTED":"REAL",s.classId,s.confidence,s.txDeg,s.tyDeg,s.distIn*2.54);
    }
    private static String number(double n) { return Double.isFinite(n)?Double.toString(n):"missing"; }
    private static String fmt(String format,Object... args) { return String.format(Locale.US,format,args); }

    private static final class Frame {
        final String phase,reason,target,body,candidate,lastMovement,lastWheels,lastTarget;
        final LimelightDetectionSource.Diagnostics camera;
        final double loopMs;
        final int streak,required,allowed,low,attempts,confirmed,failed;
        final boolean rangeWarning;
        Frame(String phase,String reason,String target,LimelightDetectionSource.Diagnostics camera,double loopMs,
              String body,int streak,int required,int allowed,int low,String candidate,int attempts,int confirmed,
              int failed,String lastMovement,String lastWheels,String lastTarget,boolean rangeWarning) {
            this.phase=phase;this.reason=reason;this.target=target;this.camera=camera;this.loopMs=loopMs;this.body=body;
            this.streak=streak;this.required=required;this.allowed=allowed;this.low=low;this.candidate=candidate;
            this.attempts=attempts;this.confirmed=confirmed;this.failed=failed;this.lastMovement=lastMovement;
            this.lastWheels=lastWheels;this.lastTarget=lastTarget;this.rangeWarning=rangeWarning;
        }
    }
}
