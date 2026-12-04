package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

@Disabled
@Config
@TeleOp(name="MAIN_MAIN_V1", group="MAIN")
public class MAIN_MAIN_V1 extends LinearOpMode {

    private static double outtakePower = 0.575;
    public static double kTurn = 0.025;
    // Intake and outtake and flower toggle flags
    private boolean intakeToggle = false;
    private boolean lastRB = false;   // previous right bumper state
    private boolean outtakeToggle = false;
    private boolean lastLB = false;
    private boolean flowerToggle = false;
    private boolean lastXB = false;
    // manual mode flags
    private boolean manualMode = false;
    private boolean xWasPressed = false;

    @Override
    public void runOpMode() {
        // Hardware Mapping
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "fl"); // port 0
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "bl"); // port 1
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "fr"); // port 2
        DcMotor backRight = hardwareMap.get(DcMotor.class, "br"); // port 3

        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);

        OuttakeSubsystem outtake = new OuttakeSubsystem(hardwareMap);

        Pose2d beginPose = new Pose2d(-40, -52, Math.toRadians(0)); // TODO must match end of AUTO
        MecanumDrive drive = new MecanumDrive(hardwareMap, beginPose);
        TurretSubsystem turret = new TurretSubsystem(hardwareMap, false);

        // Motor Directions
        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.FORWARD);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        // Zero Power Behavior
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Limelight Initialization
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();

        // FTC Dashboard and Camera Stream
        FtcDashboard dashboard = FtcDashboard.getInstance();
        dashboard.startCameraStream(limelight, 30);

        waitForStart();

        while (opModeIsActive()) {

            double ly = -gamepad1.left_stick_y; // Forward/Backward
            double lx = gamepad1.left_stick_x;  // Strafe
            double rx = gamepad1.right_stick_x; // Turn

            // INTAKE CONTROLS/TOGGLE
            boolean rb = gamepad1.right_bumper;

            if (rb && !lastRB) {
                intakeToggle = !intakeToggle;
            }
            lastRB = rb;

            if (gamepad1.right_trigger > 0.1) {
                intake.reverse();
            }
            else if (intakeToggle) {
                intake.intake();
            }
            else {
                intake.stop();
            }

            // OUTTAKE POWER SELECTION
            if(gamepad1.dpad_down) {
                outtakePower = 0.575;
            } else if(gamepad1.dpad_up) {
                outtakePower = 0.62;
            //} //else if(gamepad1.dpad_right) {
                //outtakePower = 0.60;
            } else if(gamepad1.dpad_left) {
                outtakePower = 0.60;
            }

            // OUTTAKE CONTROLS/TOGGLE
            boolean lb = gamepad1.left_bumper;

            if (lb && !lastLB) {
                outtakeToggle = !outtakeToggle;
            }
            lastLB = lb;

            if(outtakeToggle) {
                outtake.runOuttake(outtakePower);
            }
            else if (gamepad1.left_trigger > 0.1) {
                outtake.runOuttake(1.0);
            }
            else outtake.stop();

            // FLOWER SCOOP TOGGLE
            boolean xb = gamepad1.x;

            if (xb && !lastXB) {
                flowerToggle = !flowerToggle;
            }
            lastXB = xb;

            if (flowerToggle) {
                intake.flowerDown();
            }
            else {
                intake.flowerUp();
            }

            // LAUNCH SERVO CONTROL
            if (gamepad1.a) {
                intake.intake();
                outtake.openFeedServo();
            }
            else {
                outtake.closeFeedServo();
            }

            // TURRET SUBSYSTEM
            drive.updatePoseEstimate();
            Pose2d robotPose = drive.localizer.getPose();

            // Toggle between automatic and manual aiming
            if (gamepad2.x && !xWasPressed) {
                manualMode = !manualMode;
            }
            xWasPressed = gamepad2.x;

            if (manualMode) {
                turret.manualControl(gamepad2.right_stick_x);
            } else {
                turret.update(robotPose);
            }

            // POSE RESET
            if (gamepad1.dpad_right) {
                drive.updatePoseEstimate();
                drive.localizer.setPose(new Pose2d(64, -64, Math.toRadians(0)));
            }

            telemetry.addData("Turret Mode", manualMode ? "MANUAL" : "AUTO");

            telemetry.addLine("--- TURRET ---");
            telemetry.addData("Robot X", robotPose.position.x);
            telemetry.addData("Robot Y", robotPose.position.y);
            telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading.toDouble()));

            telemetry.addData("Turret Encoder", turret.getCurrentPosition());
            telemetry.addData("Turret Target", turret.getTargetPosition());

            // MANUAL AUTO AIM
            if(gamepad1.y) {
                LLResult result = limelight.getLatestResult();

                if (result != null && result.isValid() && !result.getFiducialResults().isEmpty()) {
                    LLResultTypes.FiducialResult tag = result.getFiducialResults().get(0);

                    // TODO only target certain apriltags or just the red or blue tags
                    // Auto Aim (Limelight Steering)
                    double tagX = tag.getTargetXDegrees();
                    rx = Range.clip(tagX * kTurn, -0.5, 0.5);

                    // Power vs Distance
                    Pose3D pose = tag.getTargetPoseCameraSpace();
                    double distanceMeters = Math.hypot(pose.getPosition().x, pose.getPosition().z);
                    double distanceInches = distanceMeters * 39.37;

                    // TODO add power for distance if needed
                    //if (distanceInches < 24) outtakePower = 0.4;
                    //else if (distanceInches < 36) outtakePower = 0.4;
                    //else if (distanceInches < 48) outtakePower = 0.4;
                    //else outtakePower = 0.4;

                    // Telemetry
                    telemetry.addData("AprilTag ID", tag.getFiducialId());
                    telemetry.addData("Tag X", "%.1f degrees", tagX);
                    telemetry.addData("Auto Turn", "%.2f", rx);
                    telemetry.addData("Distance", "%.1f inches", distanceInches);
                    telemetry.addData("Target Velocity", "%.0f ticks/sec", outtake.getVelocity());
                } else {
                    telemetry.addData("AprilTag", "Not Detected");
                }
            }

            // Driving Calculations
            double denominator = Math.max(Math.abs(ly) + Math.abs(lx) + Math.abs(rx), 1.0);
            frontLeft.setPower((ly + lx + rx) / denominator);
            backLeft.setPower((ly - lx + rx) / denominator);
            frontRight.setPower((ly - lx - rx) / denominator);
            backRight.setPower((ly + lx - rx) / denominator);

            telemetry.addLine("--- TELEMETRY ---");
            telemetry.addData("Intake Power (1.0 max)", intake.getPower());
            telemetry.addData("Outtake Power (1.0 max)", outtakePower);
            telemetry.addData("Outtake Velocity (2800 max)", outtake.getVelocity());
            telemetry.update();

            // TODO add dashboard telemetry

        }
        intake.stop();
        outtake.stop();
        turret.stop();
        limelight.stop();
    }
}