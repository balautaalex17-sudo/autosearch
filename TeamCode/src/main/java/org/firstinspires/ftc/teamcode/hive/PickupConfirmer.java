package org.firstinspires.ftc.teamcode.hive;

@FunctionalInterface
public interface PickupConfirmer {
    boolean isBallInIntake();
    default void sample() {}
    default void reset() {}
}
