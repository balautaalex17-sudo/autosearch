package org.firstinspires.ftc.teamcode.hive.wrapper;

import org.firstinspires.ftc.teamcode.hive.BallTracker;

public enum BallColor {
    RED   (BallTracker.CLASS_RED),
    BLUE  (BallTracker.CLASS_BLUE),
    YELLOW(BallTracker.CLASS_YELLOW_NEUTRAL);

    public final int classId;

    BallColor(int classId) {
        this.classId = classId;
    }

    public static BallColor fromClassId(int classId) {
        for (BallColor c : values()) {
            if (c.classId == classId) return c;
        }
        return null;
    }
}
