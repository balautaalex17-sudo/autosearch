package org.firstinspires.ftc.teamcode.hive.tests;

import java.util.Collections;
import org.firstinspires.ftc.teamcode.hive.*;
import org.firstinspires.ftc.teamcode.hive.robot.RobotCalibration;

/** Replays candidate flicker with a deterministic clock and disposable motors. */
public final class CandidateStopTest {
    static int checks;
    static boolean followVisibleTarget;
    static void check(boolean ok,String message) { checks++;if(!ok)throw new AssertionError(message); }
    static final BallTracker.RawDet BALL=new BallTracker.RawDet(0,0,10,.95,2);
    static final class Rig {
        final RobotHarness.ScriptedSource source=new RobotHarness.ScriptedSource();
        final BallTracker tracker=new BallTracker(source);
        final MockMotor lf=new MockMotor(),rf=new MockMotor(),lb=new MockMotor(),rb=new MockMotor(),intake=new MockMotor();
        final long[] clock={1_000_000_000L};
        final BallChaseController control=new BallChaseController(tracker,lf,rf,lb,rb,intake,()->clock[0]);
        Rig() { tracker.setAllowedClasses(0);control.setFollowVisibleTarget(followVisibleTarget);control.start(); }
        void frame(long ms,BallTracker.RawDet ball) {
            source.feed(ball==null?Collections.emptyList():Collections.singletonList(ball));repeat(ms);
        }
        void repeat(long ms) { clock[0]=1_000_000_000L+ms*1_000_000L;control.update(); }
        boolean stopped() { return lf.power==0&&rf.power==0&&lb.power==0&&rb.power==0&&intake.power==0; }
        boolean searching() { return lf.power>0&&rf.power<0&&lb.power>0&&rb.power<0&&intake.power==0; }
    }
    public static void main(String[] args) throws Exception {
        run(false);
        run(true);
        System.out.println("CandidateStopTest: "+checks+" checks passed in distance and visible-target modes; no robot access");
    }
    static void run(boolean follow) throws Exception {
        followVisibleTarget=follow;
        new RobotCalibration().apply();
        check(HiveConfig.CANDIDATE_LOST_HOLD_MS==500,"Default candidate gap hold is half a second");
        Rig r=new Rig();r.frame(0,null);check(r.searching(),"Empty scene searches normally");
        r.frame(20,BALL);check(r.stopped(),"First candidate immediately zeroes all wheels and intake");
        r.frame(30,null);check(r.stopped(),"One missing frame cannot restart rotation");
        r.frame(100,new BallTracker.RawDet(0,0,10,.5,2));check(r.stopped(),"Brief low-confidence frame keeps the stop");
        r.frame(150,new BallTracker.RawDet(1,0,10,.95,2));check(r.stopped(),"Wrong colour cannot authorize motion during the hold");
        r.frame(200,BALL);check(r.stopped()&&r.tracker.getConfirmStreak()==1,"Fresh candidate restarts confirmation while stopped");
        r.frame(250,null);check(r.stopped(),"Another gap still keeps all motors at zero");
        r.frame(699,null);check(r.stopped(),"Hold lasts through 499ms since the fresh candidate");
        r.frame(700,null);check(r.searching(),"Search resumes at 500ms if the candidate never returns");

        Rig reacquire=new Rig();reacquire.frame(0,null);reacquire.frame(20,BALL);reacquire.frame(40,null);
        reacquire.frame(80,BALL);check(reacquire.stopped()&&reacquire.tracker.getConfirmStreak()==1,"Gap breaks confirmation; old observations are not reused");
        reacquire.repeat(90);check(reacquire.stopped()&&reacquire.tracker.getConfirmStreak()==1,"Repeated camera frame cannot confirm a ball");
        reacquire.frame(120,BALL);check(reacquire.stopped(),"Second distinct frame still holds");
        reacquire.frame(160,BALL);check(reacquire.lf.power>0&&reacquire.rf.power>0&&reacquire.intake.power==(follow?0:HiveConfig.INTAKE_POWER),"Three new confirming frames permit approach with the correct intake behavior");

        Rig repeats=new Rig();repeats.frame(0,BALL);repeats.repeat(400);repeats.frame(510,null);
        check(repeats.searching(),"Re-reading an old candidate frame cannot extend the gap timer");

        double sweep=HiveConfig.SEARCH_SWEEP_DEG;
        try {
            HiveConfig.SEARCH_SWEEP_DEG=10; // About 111ms of the configured search command.
            Rig timed=new Rig();timed.frame(0,null);timed.frame(20,BALL);
            for(int ms:new int[]{100,200,300,400,519}) { timed.frame(ms,null);check(timed.stopped()&&!timed.control.isDone(),"Candidate hold does not spend the rotation budget"); }
            timed.frame(520,null);check(timed.searching(),"Half-second hold did not exhaust the sweep");
            timed.frame(600,null);check(timed.searching(),"Only 100ms of commanded search has accumulated");
            timed.frame(620,null);check(timed.control.isDone()&&timed.stopped(),"Sweep still ends after enough actual search-command time");
        } finally { HiveConfig.SEARCH_SWEEP_DEG=sweep; }

        Rig fault=new Rig();fault.frame(0,BALL);fault.frame(50,null);fault.source.staleness=201;fault.repeat(60);
        check(fault.stopped()&&fault.control.isDone()&&fault.control.getStopReason().equals("Camera fault"),"Camera failure overrides the hold immediately");
        Rig aborted=new Rig();aborted.frame(0,BALL);aborted.control.abort();aborted.frame(100,null);
        check(aborted.stopped()&&!aborted.control.isActive(),"STOP during candidate hold cannot restart the robot");
        aborted.control.start();aborted.frame(110,null);check(aborted.searching(),"New run clears the previous candidate hold");
        double budget=HiveConfig.HUNT_BUDGET_SEC;
        try {
            Rig timeout=new Rig();timeout.frame(0,BALL);HiveConfig.HUNT_BUDGET_SEC=.001;
            Thread.sleep(5);timeout.repeat(10);
            check(timeout.stopped()&&timeout.control.getStopReason().equals("Hunt time limit reached"),"Candidate checks cannot bypass the total hunt deadline");
        } finally { HiveConfig.HUNT_BUDGET_SEC=budget; }
    }
}
