package org.firstinspires.ftc.teamcode.hive;

import java.util.List;
import java.util.Locale;

/** Short-lived floor target in Pinpoint's coordinate frame. Never writes hardware. */
public final class CoordinateTarget {
    private boolean hasTarget;
    private double x,y,travel;
    private int colour;
    private long seenAt,lastFrame=Long.MIN_VALUE;
    private RobotPoseSource.Sample previous;
    private String fault;
    public boolean visible;
    public double range,bearingDeg;

    public void reset() {
        hasTarget=false; visible=false; previous=null; fault=null;
        lastFrame=Long.MIN_VALUE; travel=0; range=bearingDeg=Double.NaN;
    }

    public String update(RobotPoseSource.Sample pose, List<BallTracker.RawDet> detections,
                         long frame, long cameraAgeMs, long now) {
        fault=pose==null?"No Pinpoint pose":pose.problem(now);
        if (fault!=null) { hasTarget=false; return fault; }
        if (previous!=null) {
            double dt=(pose.readAtNanos-previous.readAtNanos)/1e9;
            double step=Math.hypot(pose.x-previous.x,pose.y-previous.y);
            double turn=Math.abs(wrap(pose.heading-previous.heading));
            if (dt<0 || step>2+120*Math.max(0,dt) || turn>Math.toRadians(15)+8*Math.max(0,dt)) {
                hasTarget=false; fault="Pinpoint pose jumped"; return fault;
            }
            travel+=step;
        }
        previous=pose;
        if (hasTarget && (ageMs(now)>HiveConfig.COORD_PREDICT_MS || travel>HiveConfig.COORD_PREDICT_TRAVEL_IN)) hasTarget=false;
        boolean newFrame=frame!=lastFrame;
        if (newFrame) {
            lastFrame=frame;
            visible=false;
            double[] best=null;
            BallTracker.RawDet selected=null;
            double score=Double.POSITIVE_INFINITY;
            if (detections!=null) for (BallTracker.RawDet d:detections) {
                double[] p=project(d,pose);
                if (p==null) continue;
                double distance=Math.hypot(p[0]-pose.x,p[1]-pose.y);
                if (distance>HiveConfig.COORD_MAX_RANGE_IN) continue;
                double candidate=hasTarget?Math.hypot(p[0]-x,p[1]-y):distance;
                if (hasTarget && (d.classId!=colour || candidate>HiveConfig.COORD_MATCH_RADIUS_IN)) continue;
                if (candidate<score) { score=candidate; best=p; selected=d; }
            }
            if (best!=null) {
                x=best[0]; y=best[1]; colour=selected.classId;
                // Re-polling this camera image never moves the target or renews its age.
                seenAt=now-Math.max(0,cameraAgeMs)*1_000_000L;
                hasTarget=true; visible=true; travel=0;
            }
        }
        if (hasTarget) {
            double dx=x-pose.x,dy=y-pose.y;
            range=Math.hypot(dx,dy);
            bearingDeg=-Math.toDegrees(wrap(Math.atan2(dy,dx)-pose.heading)); // clockwise positive
        } else { range=bearingDeg=Double.NaN; visible=false; }
        return null;
    }

    private double[] project(BallTracker.RawDet d,RobotPoseSource.Sample pose) {
        if (d==null || !Double.isFinite(d.confidence) || d.confidence<HiveConfig.MIN_CONF
                || !Double.isFinite(d.txDeg) || !Double.isFinite(d.tyDeg)) return null;
        double c=Math.cos(pose.heading),s=Math.sin(pose.heading);
        double cameraX=pose.x+HiveConfig.CAM_X_OFFSET*c-HiveConfig.CAM_Y_OFFSET*s;
        double cameraY=pose.y+HiveConfig.CAM_X_OFFSET*s+HiveConfig.CAM_Y_OFFSET*c;
        double[] p=BallMath.ballFieldPos(cameraX,cameraY,Math.toDegrees(pose.heading),
                d.txDeg,d.tyDeg,HiveConfig.CAM_PITCH_DEG,HiveConfig.CAM_H,HiveConfig.BALL_H);
        return p!=null && Double.isFinite(p[0]) && Double.isFinite(p[1])?p:null;
    }

    public boolean hasTarget() { return hasTarget; }
    public int colour() { return colour; }
    public long ageMs(long now) { return Math.max(0,(now-seenAt)/1_000_000L); }
    public String describe(long now) {
        if (fault!=null) return fault;
        if (!hasTarget) return "No usable coordinate target";
        return String.format(Locale.US,"%s ESTIMATE cls=%d X=%.1f Y=%.1f in | range=%.1fcm bearing=%+.1fdeg age=%dms",
                visible?"SEEN":"PREDICTED",colour,x,y,range*2.54,bearingDeg,ageMs(now));
    }
    private static double wrap(double angle) { return Math.atan2(Math.sin(angle),Math.cos(angle)); }
}
