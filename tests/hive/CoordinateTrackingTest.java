package org.firstinspires.ftc.teamcode.hive.tests;

import java.util.Collections;
import org.firstinspires.ftc.teamcode.hive.*;
import org.firstinspires.ftc.teamcode.hive.robot.RobotCalibration;

/** Deterministic camera/odometry replays, without devices or wall-clock sleeps. */
public final class CoordinateTrackingTest {
    static int checks;
    static long now = 1_000_000_000L;
    static RobotPoseSource.Sample pose(double x,double y,double h) {
        return new RobotPoseSource.Sample(x,y,Math.toRadians(h),now,null);
    }
    // Independent inverse projection: what the camera would see for a known floor ball.
    static BallTracker.RawDet ball(double bx,double by,RobotPoseSource.Sample p) {
        double c=Math.cos(p.heading),s=Math.sin(p.heading),pitch=Math.toRadians(HiveConfig.CAM_PITCH_DEG);
        double x=(bx-p.x)*c+(by-p.y)*s-HiveConfig.CAM_X_OFFSET;
        double y=-(bx-p.x)*s+(by-p.y)*c-HiveConfig.CAM_Y_OFFSET;
        double z=HiveConfig.BALL_H-HiveConfig.CAM_H;
        double f=x*Math.cos(pitch)-z*Math.sin(pitch);
        double u=x*Math.sin(pitch)+z*Math.cos(pitch);
        return new BallTracker.RawDet(0,Math.toDegrees(Math.atan2(-y,f)),Math.toDegrees(Math.atan2(u,f)),.95,2);
    }
    static void observe(CoordinateTarget t,RobotPoseSource.Sample p,BallTracker.RawDet b,long frame) {
        check(t.update(p,b==null?Collections.emptyList():Collections.singletonList(b),frame,0,now)==null,"valid pose");
    }
    public static void main(String[] args) {
        new RobotCalibration().apply();
        geometryAndAssociation();
        expiryAndFaults();
        controller();
        System.out.println("CoordinateTrackingTest: "+checks+" checks passed (simulated poses and frames)");
    }
    static void geometryAndAssociation() {
        CoordinateTarget t=new CoordinateTarget();
        RobotPoseSource.Sample p=pose(0,0,0);
        BallTracker.RawDet first=ball(40,0,p);
        observe(t,p,first,1);
        near(t.range,40,"single frame range"); near(t.bearingDeg,0,"centred target");
        now+=50_000_000L;
        observe(t,pose(1,0,0),first,1);
        near(t.range,39,"duplicate image must not drag world target forward with robot");
        check(t.ageMs(now)==50,"duplicate cannot reset observation age");
        now+=50_000_000L;
        observe(t,pose(1,0,20),null,2);
        near(t.bearingDeg,20,"CCW robot rotation makes remembered ball lie to the right");
        check(!t.visible,"empty image predicts");
        now+=50_000_000L;
        p=pose(1,0,40);
        observe(t,p,ball(40,0,p),3);
        near(t.bearingDeg,40,"reacquisition uses world coordinates despite more than 12 degrees of angle change");
        check(t.visible && t.ageMs(now)==0,"new matching real observation refreshes target");
        now+=30_000_000L;
        observe(t,pose(1,0,40),new BallTracker.RawDet(1,0,-15,.99,2),4);
        check(!t.visible && t.colour()==0,"another colour cannot replace locked ball");
        now+=30_000_000L;
        p=pose(1,0,40);
        observe(t,p,ball(80,40,p),5);
        near(t.range,39,"distant same-colour distractor cannot move lock");
        t.reset();
        HiveConfig.CAM_X_OFFSET=4; HiveConfig.CAM_Y_OFFSET=2;
        p=pose(10,-20,90); observe(t,p,ball(10,20,p),6);
        near(t.range,40,"camera offsets rotate with robot"); near(t.bearingDeg,0,"rotated camera offsets preserve heading");
        new RobotCalibration().apply();
    }
    static void expiryAndFaults() {
        CoordinateTarget t=new CoordinateTarget();
        RobotPoseSource.Sample p=pose(0,0,0); BallTracker.RawDet b=ball(40,0,p);
        observe(t,p,b,1);
        now+=251_000_000L; observe(t,pose(0,0,0),b,1);
        check(!t.hasTarget(),"duplicate observation expires after 250ms");
        now+=10_000_000L; observe(t,pose(0,0,0),b,2);
        check(t.hasTarget(),"a new real frame can reacquire");
        now+=50_000_000L; observe(t,pose(3.1,0,0),null,3);
        check(!t.hasTarget(),"blind travel cap expires target");
        t.reset();
        observe(t,pose(0,0,0),b,4);
        now+=20_000_000L;
        check(t.update(pose(30,0,0),Collections.emptyList(),5,0,now).contains("jumped"),"pose reset/jump rejected");
        t.reset();
        check(t.update(pose(Double.NaN,0,0),Collections.emptyList(),6,0,now).contains("Invalid"),"NaN pose rejected");
        t.reset();
        RobotPoseSource.Sample stale=new RobotPoseSource.Sample(0,0,0,now-101_000_000L,null);
        check(t.update(stale,Collections.emptyList(),7,0,now).contains("Stale"),"slow odometry read rejected");
        t.reset();
        observe(t,pose(0,0,0),new BallTracker.RawDet(0,0,30,.95,2),8);
        check(!t.hasTarget(),"ray above ball-height plane rejected");
        observe(t,pose(0,0,0),ball(150,0,pose(0,0,0)),9);
        check(!t.hasTarget(),"excessively distant estimate rejected");
        observe(t,pose(0,0,0),new BallTracker.RawDet(0,b.txDeg,b.tyDeg,.84,2),10);
        check(!t.hasTarget(),"lowered confidence is not part of one-frame acceptance");
    }
    static void controller() {
        RobotHarness.ScriptedSource source=new RobotHarness.ScriptedSource();
        BallTracker tracker=new BallTracker(source); tracker.setAllowedClasses(0);
        MockMotor lf=new MockMotor(),rf=new MockMotor(),lb=new MockMotor(),rb=new MockMotor(),intake=new MockMotor();
        RobotPoseSource.Sample[] p={pose(0,0,0)};
        BallChaseController c=new BallChaseController(tracker,lf,rf,lb,rb,intake,()->now);
        c.setCoordinateTracking(()->p[0]); c.start(); c.update();
        check(tracker.getConfirmationFrames()==1,"active coordinate mode overrides reusable three-frame default");
        near(lf.power,.45,"initial search left"); near(rf.power,-.45,"initial search right");
        source.feed(Collections.singletonList(ball(40,0,p[0]))); c.update();
        near(c.getCommandedForward(),.25,"first accepted frame drives");
        now+=40_000_000L; p[0]=pose(1,0,0); source.feed(Collections.emptyList()); c.update();
        near(c.getCommandedForward(),.10,"camera gap uses slow approach");
        now+=40_000_000L; p[0]=pose(1,0,20); c.update();
        near(c.getCommandedForward(),0,"turn before driving when estimate lies outside drive angle");
        check(c.getCommandedTurn()>0,"steering compensates for rotation during gap");
        now+=180_000_000L; p[0]=pose(1,0,20); c.update();
        near(lf.power,0,"expired target stops left"); near(rf.power,0,"expired target stops right");
        check(c.getDecisionReason().contains("expired"),"loss never restarts search after acquisition");
        now+=20_000_000L; p[0]=pose(1,0,0);
        source.feed(Collections.singletonList(ball(18,0,p[0]))); c.update();
        near(c.getCommandedForward(),.03,"slows near estimated stop range");
        now+=40_000_000L; p[0]=pose(2.1,0,0); source.feed(Collections.emptyList()); c.update();
        near(lf.power,0,"odometry alone reaches stopping distance"); near(rf.power,0,"standoff zero outputs");
        check(c.getDecisionReason().contains("stopping distance"),"estimated arrival is shown");
        check(intake.power==0 && c.getPickups()==0,"coordinate approach never runs pickup");
        p[0]=new RobotPoseSource.Sample(0,0,0,now,"Pinpoint FAULT_NO_PODS_DETECTED"); c.update();
        check(c.isDone() && c.getStopReason().contains("FAULT_NO_PODS"),"odometry fault ends hunt");
        p[0]=pose(0,0,0); c.start(); source.feed(Collections.singletonList(ball(40,0,p[0]))); c.update();
        check(c.getCommandedForward()>0,"restart forgets prior pose and expired target");
        source.staleness=201; c.update();
        check(c.isDone() && c.getStopReason().equals("Camera fault") && lf.power==0 && rf.power==0,"camera fault never authorizes prediction");
        c.abort(); check(lf.power==0 && rb.power==0 && intake.power==0,"abort stops every output");
        source.staleness=0; c.start();
        c.setCoordinateTracking(()->{source.staleness=201;return p[0];}); c.update();
        check(c.isDone() && c.getStopReason().equals("Camera fault") && lf.power==0,
                "camera becoming stale during odometry read stops in the same update");
    }
    static void near(double got,double expected,String message) {check(Math.abs(got-expected)<1e-6,message+": "+got);}
    static void check(boolean ok,String message) {checks++;if(!ok)throw new AssertionError(message);}
}
