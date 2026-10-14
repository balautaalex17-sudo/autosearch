package org.firstinspires.ftc.teamcode.hive;

import java.util.function.BooleanSupplier;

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
