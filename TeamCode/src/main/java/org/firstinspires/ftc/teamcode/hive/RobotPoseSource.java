package org.firstinspires.ftc.teamcode.hive;

/** One odometry reading: inches, forward X / left Y, counterclockwise radians. */
public interface RobotPoseSource {
    Sample read();

    final class Sample {
        public final double x, y, heading;
        public final long readAtNanos;
        public final String problem;

        public Sample(double x, double y, double heading, long readAtNanos, String problem) {
            this.x=x; this.y=y; this.heading=heading; this.readAtNanos=readAtNanos; this.problem=problem;
        }

        public String problem(long now) {
            if (problem!=null) return problem;
            if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) return "Invalid Pinpoint pose";
            if (now<readAtNanos || (now-readAtNanos)/1e6>HiveConfig.COORD_POSE_MAX_AGE_MS) return "Stale Pinpoint read";
            return null;
        }
    }
}
