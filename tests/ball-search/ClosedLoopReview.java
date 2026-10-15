import java.util.*;
import org.firstinspires.ftc.teamcode.Auto.BallSearchController;
import org.firstinspires.ftc.teamcode.Auto.BallFrameTiming;
import org.firstinspires.ftc.teamcode.Auto.BallSearchController.*;

/** Synthetic pixel feedback fixtures, not a physical stopping-distance model.
 * Assumptions: 4 px/degree, 240 deg/s at full turn, area growth 2400 px/s at full forward.
 * Pinpoint relocation speed is assumed 50 in/s at full forward. No real ball diameter is used.
 */
public class ClosedLoopReview {
    static final double DT=.01, STOP_AREA=2400;
    static int scenarios;
    static final class Frame {
        final double captured, completed;
        final List<Target> targets;
        Frame(double c,double d,List<Target> t){captured=c;completed=d;targets=t;}
    }
    static double wrap(double degrees) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(degrees)),Math.cos(Math.toRadians(degrees))));
    }
    static void run(String name,double[][] initial,double fps,double delay,double noise,String mode) {
        double[][] balls=new double[initial.length][];
        for(int i=0;i<balls.length;i++)balls[i]=initial[i].clone();
        Settings s=new Settings();s.stopBlobAreaPixels=STOP_AREA;
        BallSearchController c=new BallSearchController(s);BallFrameTiming timing=new BallFrameTiming();
        ArrayDeque<Frame> queue=new ArrayDeque<>();Frame frame=null;
        Random rng=new Random(482);
        double headingCW=0,x=0,y=0,nextCapture=0,end=0,selectedInitialArea=Double.NaN;
        int forwardTicks=0,faultMoves=0,alignmentForward=0,lossMoves=0,clippedMoves=0;
        boolean selected=false;
        for(int tick=0;tick<=2801;tick++) {
            double now=tick*DT;end=now;
            if(now+1e-8>=nextCapture) {
                nextCapture+=1/fps;
                boolean frozen=mode.equals("freeze")&&now>=3;
                boolean dropped=mode.equals("dropout")&&now>=3&&now<3.45;
                if(!frozen&&!dropped) {
                    List<Target> targets=new ArrayList<>();
                    if(!(mode.equals("disappear")&&now>=3)) for(double[] ball:balls) {
                        double px=160+4*wrap(ball[0]-headingCW)+rng.nextGaussian()*noise;
                        double py=mode.equals("clipped")?205:120;
                        double area=ball[1],r=Math.sqrt(area/Math.PI);
                        if(px>40&&px<280&&area>=50&&area<=20000)
                            targets.add(new Target("ball",px,py,r,area,320,240));
                    }
                    queue.add(new Frame(now,now+delay,targets));
                }
            }
            while(!queue.isEmpty()&&queue.peek().completed<=now+1e-8)frame=queue.remove();
            boolean healthy=frame!=null&&timing.isFresh(now*1000,10000+frame.captured*1000,
                    Math.max(0,(now-frame.completed)*1000),0,delay*1000,200);
            if(mode.equals("outage")&&now>=3&&now<4.2)healthy=false;
            Command cmd=c.update(now,new Pose(x,y,-Math.toRadians(headingCW)),
                    healthy?frame.targets:Collections.<Target>emptyList(),healthy);
            if(!healthy&&(cmd.forward!=0||cmd.turn!=0))faultMoves++;
            if(c.getState()==State.ALIGNING&&cmd.forward!=0)alignmentForward++;
            if(mode.equals("disappear")&&healthy&&frame.targets.isEmpty()&&cmd.forward!=0
                    &&c.getState()==State.APPROACHING)lossMoves++;
            if(mode.equals("clipped")&&cmd.forward!=0)clippedMoves++;
            if(cmd.forward>0&&c.getState()==State.APPROACHING)forwardTicks++;
            if(!selected&&c.getTrackedTarget()!=null) {
                selected=true;selectedInitialArea=c.getTrackedTarget().areaPixels;
            }
            if(c.getState()==State.ARRIVED||c.getState()==State.STOPPED)break;
            headingCW+=cmd.turn*240*DT;
            x+=cmd.forward*50*Math.cos(Math.toRadians(headingCW))*DT;
            y-=cmd.forward*50*Math.sin(Math.toRadians(headingCW))*DT;
            if(c.getState()==State.APPROACHING)
                for(double[] ball:balls)ball[1]+=cmd.forward*2400*DT;
        }
        Target target=c.getTrackedTarget();
        double area=target==null?Double.NaN:target.areaPixels;
        System.out.printf(Locale.ROOT,"%s state=%s time=%.2f area=%.1f relocations=%d approachTicks=%d%n",
                name,c.getState(),end,area,c.getRelocations(),forwardTicks);
        if(faultMoves!=0||alignmentForward!=0||lossMoves!=0||clippedMoves!=0)
            throw new AssertionError(name+": invalid motor command after fault/loss or before alignment");
        if(end>28.01||c.getRelocations()>2)throw new AssertionError(name+": exceeded search bounds");
        boolean mustStop=initial.length==0||mode.equals("freeze")||mode.equals("outage")
                ||mode.equals("disappear")||mode.equals("clipped")||mode.equals("slow")
                ||mode.equals("excessive");
        if(mustStop) {
            if(c.getState()!=State.STOPPED)throw new AssertionError(name+": expected bounded stop");
            if(mode.equals("slow")&&forwardTicks!=0)throw new AssertionError(name+": insufficient fresh alignment allowed approach");
            if(mode.equals("excessive")&&(forwardTicks!=0||end>1.1))
                throw new AssertionError(name+": excessive latency did not stop promptly");
            if(mode.equals("freeze")&&(forwardTicks==0||end>4.4))
                throw new AssertionError(name+": freeze not detected after actual approach");
            if(initial.length==0&&c.getRelocations()!=2)
                throw new AssertionError(name+": empty search did not perform its relocation budget");
        } else {
            if(c.getState()!=State.ARRIVED)throw new AssertionError(name+": did not reach measured stop area");
            if(area<STOP_AREA||(selectedInitialArea<STOP_AREA&&area>STOP_AREA+100))
                throw new AssertionError(name+": unreasonable measured-size overshoot");
            if(selectedInitialArea>=STOP_AREA&&forwardTicks!=0)
                throw new AssertionError(name+": already-at-stop ball caused unnecessary approach");
            if(name.equals("multiple_visible")&&selectedInitialArea!=900)
                throw new AssertionError(name+": largest visible area was not selected");
        }
        scenarios++;
    }
    public static void main(String[] args) {
        run("center_30fps_70ms",new double[][]{{0,900}},30,.07,0,"normal");
        run("right_20fps_70ms",new double[][]{{20,900}},20,.07,0,"normal");
        run("left_20fps_70ms",new double[][]{{-20,900}},20,.07,0,"normal");
        run("outside_ROI_search",new double[][]{{70,900}},20,.07,0,"normal");
        run("noise_0.8px",new double[][]{{10,900}},20,.1,.8,"normal");
        run("multiple_visible",new double[][]{{-18,450},{10,900}},20,.08,.5,"normal");
        run("outage_during_approach",new double[][]{{0,900}},20,.08,.5,"outage");
        run("target_disappears",new double[][]{{0,900}},20,.08,.5,"disappear");
        run("empty_scene",new double[][]{},20,.08,0,"normal");
        run("frozen_capture",new double[][]{{0,900}},20,.08,.5,"freeze");
        run("dropped_frames_450ms",new double[][]{{0,900}},20,.08,.5,"dropout");
        run("slow_10fps_150ms",new double[][]{{0,900}},10,.15,0,"slow");
        run("excessive_processing_300ms",new double[][]{{0,900}},20,.3,0,"excessive");
        run("clipped_circle",new double[][]{{0,900}},20,.07,0,"clipped");
        run("already_at_stop_area",new double[][]{{0,2400}},20,.07,0,"normal");
        run("already_larger_than_stop",new double[][]{{0,2600}},20,.07,0,"normal");
        run("15fps_90ms",new double[][]{{15,900}},15,.09,.5,"normal");
        run("60fps_20ms",new double[][]{{-15,900}},60,.02,.8,"normal");
        System.out.println("PASS: "+scenarios+" pixel-feedback closed-loop scenarios; no physical distance claims");
    }
}
