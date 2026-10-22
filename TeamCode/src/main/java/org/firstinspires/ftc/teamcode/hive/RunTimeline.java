package org.firstinspires.ftc.teamcode.hive;

import java.util.ArrayList;
import java.util.List;

/** One summary for every elapsed second, using command history rather than measured motion. */
public final class RunTimeline {
    private static final long SECOND_NS=1_000_000_000L;
    private final List<Second> seconds=new ArrayList<>();
    private long start, through;
    private boolean started, finished;
    private String command="Starting, stopped";

    public void begin(long now) {
        seconds.clear();
        start=through=now;
        started=true; finished=false;
        command="Starting, stopped";
    }

    public void record(long now,String nextCommand) {
        if (!started || finished) return;
        advance(now);
        command=nextCommand;
    }

    public void finish(long now) {
        if (!started || finished) return;
        advance(now);
        finished=true;
    }

    private void advance(long now) {
        // Assign [through, now) to the command last issued. Exactly 5s produces 5 rows.
        while (through<now) {
            int index=(int)((through-start)/SECOND_NS);
            if (index==seconds.size()) seconds.add(new Second());
            seconds.get(index).add(command);
            through=Math.min(now,start+(index+1L)*SECOND_NS);
        }
    }

    public boolean hasStarted() { return started; }
    public double durationSeconds() { return started?(through-start)/1e9:0; }
    public boolean lastSecondPartial() { return started && (through-start)%SECOND_NS!=0; }

    /** A new list of text only; rendering cannot advance time or mutate recorded evidence. */
    public List<String> rows() {
        List<String> result=new ArrayList<>();
        for(Second second:seconds) result.add(second.describe());
        return result;
    }

    private static final class Second {
        private final List<String> actions=new ArrayList<>();
        private String previous;
        void add(String action) {
            // Preserve reset -> restart order; only consecutive unchanged samples collapse.
            if (!action.equals(previous)) actions.add(action);
            previous=action;
        }
        String describe() {
            return String.join("; ",actions);
        }
    }
}
