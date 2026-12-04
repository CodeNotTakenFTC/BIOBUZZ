
package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.util.HashSet;
import java.util.Set;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Disabled
@Autonomous(name = "Auto_HiveTest")
public class Auto_HiveTest extends LinearOpMode {

    private Follower follower;
    private Limelight3A limelight;

    private final PoseFactory p = PoseFactory.degrees();

    private final Pose start = p.of(55, 8, 0);

    private static final int MIN_TAGS_FOR_READY = 2;

    @Override
    public void runOpMode() {

        // INITIALIZE PEDRO
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // INITIALIZE LIMELIGHT
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.addLine("Hive Test Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        // MAIN LOOP
        while (opModeIsActive()) {

            // UPDATE PEDRO
            follower.update();

            // GET LIMELIGHT RESULT
            LLResult result = limelight.getLatestResult();

            // RESET DETECTION DATA
            Set<Integer> detectedTags = new HashSet<>();

            boolean validResult = false;

            if (result != null && result.isValid()) {

                validResult = true;

                // CHECK ALL DETECTED FIDUCIALS
                for (LLResultTypes.FiducialResult tag :
                        result.getFiducialResults()) {

                    detectedTags.add(tag.getFiducialId());
                }
            }

            // COUNT UNIQUE TAGS
            int foundTags = detectedTags.size();

            // DETERMINE HIVE READINESS
            boolean cellReady = foundTags >= MIN_TAGS_FOR_READY;

            // TELEMETRY
            telemetry.addData("Limelight Valid", validResult);

            telemetry.addData("Tags Detected", foundTags);

            telemetry.addData("Tag IDs", detectedTags);

            telemetry.addData("Required Tags", MIN_TAGS_FOR_READY);

            telemetry.addData("CELL READY", cellReady);

            telemetry.addData("Robot X", follower.pose().x());
            telemetry.addData("Robot Y", follower.pose().y());

            telemetry.addData("Robot Heading",
                    Math.toDegrees(follower.pose().heading()));

            telemetry.update();
        }

        limelight.stop();
    }
}
