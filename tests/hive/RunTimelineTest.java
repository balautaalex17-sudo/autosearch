package org.firstinspires.ftc.teamcode.hive.tests;

import org.firstinspires.ftc.teamcode.hive.RunTimeline;
import java.util.List;

/** Exact interval boundaries, whole-run retention and frozen results; no hardware. */
public final class RunTimelineTest {
    static int checks;
    static void check(boolean ok,String message) { checks++; if(!ok)throw new AssertionError(message); }
    static final long S=1_000_000_000L;
    public static void main(String[] args) {
        RunTimeline run=new RunTimeline();
        run.record(100*S,"Must not appear before START");run.finish(101*S);
        check(!run.hasStarted()&&run.rows().isEmpty(),"INIT never invents run seconds");
        for(int duration:new int[]{5,10,20}) {
            long start=100*S;
            run.begin(start);run.record(start,"No confirmed ball, rotate right");
            run.record(start+2*S,"Ball seen, drive toward it");
            run.finish(start+duration*S);
            List<String> saved=run.rows();
            check(saved.size()==duration,"Exactly "+duration+" seconds has exactly "+duration+" rows");
            check(run.durationSeconds()==duration&&!run.lastSecondPartial(),"Whole-second finish has no phantom partial row");
            for(int i=0;i<duration;i++)check(saved.get(i).equals(i<2?"No confirmed ball, rotate right":"Ball seen, drive toward it"),
                    "Every second retains its own command, including the beginning and unchanged intervals");
            run.record(start+100*S,"Do not overwrite saved run");run.finish(start+200*S);
            check(run.rows().equals(saved)&&run.durationSeconds()==duration,"Cleanup and reading time cannot grow or overwrite the timeline");
            saved.clear();check(run.rows().size()==duration,"Caller cannot clear the retained rows");
        }
        run.begin(0);run.record(0,"Rotate");
        run.record(S/4,"Check ball");run.record(S/2,"Rotate");
        for(long now=S/2+10_000_000;now<S;now+=10_000_000)run.record(now,"Rotate");
        run.record(S,"Approach");run.finish(S+S/4);
        check(run.rows().size()==2&&run.lastSecondPartial(),"Partial final second is retained");
        check(run.rows().get(0).equals("Rotate; Check ball; Rotate"),"Action changes stay in order; unchanged control loops are not extra events");
        check(run.rows().get(1).equals("Approach"),"Command at the boundary belongs to the new second");
        check(run.durationSeconds()==1.25,"Duration excludes INIT and retains the partial second");
        run.begin(30*S);run.finish(30*S);
        check(run.rows().isEmpty()&&run.durationSeconds()==0&&!run.lastSecondPartial(),"Immediate stop has no invented time; new run clears previous rows");
        run.begin(40*S);run.finish(40*S+1);
        check(run.rows().size()==1&&run.lastSecondPartial(),"Sub-second run still has one partial row");
        System.out.println("RunTimelineTest: "+checks+" checks passed; no robot access");
    }
}
