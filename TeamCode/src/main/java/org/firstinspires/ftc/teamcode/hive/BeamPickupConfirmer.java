package org.firstinspires.ftc.teamcode.hive;

import java.util.function.BooleanSupplier;

/** Samples continuously, latches a newly blocked beam, and consumes each entry once. */
public final class BeamPickupConfirmer implements PickupConfirmer {
    private final BooleanSupplier blocked;
    private boolean wasBlocked, pending;
    public BeamPickupConfirmer(BooleanSupplier blocked) { this.blocked=blocked; reset(); }
    @Override public void reset() { wasBlocked=blocked.getAsBoolean(); pending=false; }
    @Override public void sample() {
        boolean now=blocked.getAsBoolean();
        if (now && !wasBlocked) pending=true;
        wasBlocked=now;
    }
    @Override public boolean isBallInIntake() {
        boolean entered=pending;
        pending=false;
        return entered;
    }
}
