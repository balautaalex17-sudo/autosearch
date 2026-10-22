package org.firstinspires.ftc.teamcode.hive;

import java.util.Locale;

/** Diagnostic mecanum translation from logical drive encoders, independent of motor commands. */
public final class DriveTravel {
    private final double cmPerTick;
    private int[] previous;
    private boolean started, available, gap;
    private double forwardTicks, rightTicks, pathTicks;

    public DriveTravel(double cmPerTick) { this.cmPerTick=cmPerTick; }

    /** Baseline only: never resets a physical encoder or changes motor mode. */
    public void begin() {
        started=true; previous=null; available=false; gap=false;
        forwardTicks=rightTicks=pathTicks=0;
    }

    public void sample(int[] ticks) {
        if (!started) return;
        available=true;
        if (previous!=null) {
            // int subtraction handles encoder rollover when one sample moves fewer than 2^31 ticks.
            double lf=ticks[0]-previous[0], rf=ticks[1]-previous[1];
            double lb=ticks[2]-previous[2], rb=ticks[3]-previous[3];
            double forward=(lf+rf+lb+rb)/4;
            double right=(lf-rf-lb+rb)/4;
            forwardTicks+=forward;
            rightTicks+=right;
            // Rotation cancels out. Forward then reverse still adds to the sampled path.
            pathTicks+=Math.hypot(forward,right);
        }
        previous=ticks.clone();
    }

    public void missing() {
        if (!started) return;
        available=false; gap=true; previous=null;
    }

    public String describe() {
        if (!started) return "No hunt started; "+(Double.isFinite(cmPerTick)&&cmPerTick>0?"encoder estimate":"cm UNCALIBRATED");
        if (!available) return "Encoder unavailable; travel unknown";
        String counts=String.format(Locale.US,"fwd=%+.0f right=%+.0f path=%.0f ticks",forwardTicks,rightTicks,pathTicks);
        if (gap) return "INCOMPLETE encoder history | "+counts;
        if (!Double.isFinite(cmPerTick) || cmPerTick<=0) return "cm UNCALIBRATED | "+counts;
        return String.format(Locale.US,"EST path=%.1fcm fwd=%+.1fcm right=%+.1fcm | %s",
                pathTicks*cmPerTick,forwardTicks*cmPerTick,rightTicks*cmPerTick,counts);
    }
}
