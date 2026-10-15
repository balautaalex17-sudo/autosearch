package org.firstinspires.ftc.teamcode.Hardware;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class LimelightGPDetection {
    public static final long MAX_RESULT_AGE_MS = 200;
    public Limelight3A limelight;
    public LimelightGPDetection(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    public LLResult getResult() {
        return limelight.getLatestResult();
    }

    public boolean hasTarget() {
        return hasTarget(getResult());
    }

    // A valid flag alone does not guarantee a recent result from our pipeline.
    public static boolean hasTarget(LLResult result) {
        if (result == null) {
            return false;
        }
        long ageMs = result.getStaleness();
        return result.isValid()
                && result.getPipelineIndex() == 0
                && ageMs >= 0 && ageMs <= MAX_RESULT_AGE_MS
                && Double.isFinite(result.getTx())
                && Double.isFinite(result.getTy())
                && PollenTargetFilter.accepts(result.getPythonOutput());
    }

    public double getTx() {
        LLResult result = limelight.getLatestResult();
        if (hasTarget(result)) {
            return result.getTx();
        }
        return 0;
    }

    public double getTy() {
        LLResult result = limelight.getLatestResult();
        if (hasTarget(result)) {
            return result.getTy();
        }
        return 0;
    }

    public void stop() {
        limelight.stop();
    }
}
