package org.firstinspires.ftc.teamcode.Hardware;

/** Accepts confirmed balls from vision/yellow_pollen.py, contract version 2. */
public final class PollenTargetFilter {
    public static final int CONTRACT_VERSION = 2;
    private PollenTargetFilter() { }

    public static boolean accepts(double[] data) {
        if (data == null || data.length < 8) return false;
        for (int i = 0; i < 8; i++) if (!Double.isFinite(data[i])) return false;
        return data[0] == 5851 && data[1] == CONTRACT_VERSION && data[2] == 1
                && data[3] >= 1 && data[3] <= 1000000000 && data[3] == Math.rint(data[3])
                && data[4] >= 0.75 && data[4] <= 1.01
                && data[5] >= 1 && data[5] <= 1.20
                && data[6] >= 0.45 && data[6] <= 0.96
                && data[7] >= 0.10 && data[7] <= 1;
    }
}
