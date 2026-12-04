package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class HiveSubsystem {

    private Limelight3A limelight;

    private boolean cellReady = false;
    private int visibleTags = 0;

    private static final int MINIMUM_TAGS = 4; // change back to 1 or 2
    private static final long MAX_RESULT_AGE_MS = 200;

    public HiveSubsystem(HardwareMap hardwareMap) {

        limelight = hardwareMap.get(
                Limelight3A.class, "limelight");

        limelight.pipelineSwitch(0);
        limelight.start();
    }

    public void update() {

        // Reset before checking the newest result
        cellReady = false;
        visibleTags = 0;

        LLResult result = limelight.getLatestResult();

        // Make sure we have a valid result
        if (result == null || !result.isValid()) {
            return;
        }

        // Reject old camera results
        long age = result.getStaleness();

        if (age < 0 || age > MAX_RESULT_AGE_MS) {
            return;
        }

        // Count the visible AprilTags
        visibleTags = result.getFiducialResults().size();

        // Two or more tags means the cell is ready
        cellReady = visibleTags >= MINIMUM_TAGS;
    }

    public boolean isCellReady() {
        //cellReady = true;  //remove
        return cellReady;
    }

    public void stop() {
        limelight.stop();
    }
}