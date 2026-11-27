package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Config
@TeleOp(name="MAIN_MAIN_V2_addPowerVSDistance", group="MAIN")
public class MAIN_MAIN_V2_addPowerVSDistance extends LinearOpMode {

    private static double outtakePower = 0.58;

    // Power calculation flags
    private boolean useAprilTagPower = false;
    private boolean useOdometryPower = false;
    private boolean outtakeManualMode = false;

    // Intake and outtake and flower toggle flags
    private boolean intakeToggle = false;
    private boolean lastRB = false;
    private boolean outtakeToggle = false;
    private boolean lastLB = false;
    private boolean flowerToggle = false;
    private boolean lastX = false;
    private boolean lastL3 = false;
    private boolean lastR3 = false;
    private boolean lastB = false;

    // manual mode flags
    private boolean manualMode = false;
    private boolean xWasPressed = false;

    // Pedro setup
    private Follower follower;

    @Override
    public void runOpMode() {
        // Hardware Mapping
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "fl"); // port 0
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "bl"); // port 1
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "fr"); // port 2
        DcMotor backRight = hardwareMap.get(DcMotor.class, "br"); // port 3

        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        OuttakeSubsystem outtake = new OuttakeSubsystem(hardwareMap);

        Pose startPose = new Pose(32, 20, 0); // TODO must match end of AUTO
        TurretSubsystem turret = new TurretSubsystem(hardwareMap, false);

        // Motor Directions
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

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

        // Pedro
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        waitForStart();

        while (opModeIsActive()) {

            double ly = -gamepad1.left_stick_y; // Forward/Backward
            double lx = gamepad1.left_stick_x;  // Strafe
            double rx = gamepad1.right_stick_x; // Turn

            // ----------------------------------------
            // INTAKE CONTROLS/TOGGLE
            // ----------------------------------------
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

            // ----------------------------------------
            // UPDATE ROBOT POSITION
            // ----------------------------------------
            follower.update();
            Pose robotPose = follower.pose();

            // ----------------------------------------
            // GET APRILTAG DISTANCE
            // ----------------------------------------
            double distanceInches = 0;
            boolean aprilTagDetected = false;

            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid() && !result.getFiducialResults().isEmpty()) {
                LLResultTypes.FiducialResult tag = result.getFiducialResults().get(0);
                Pose3D pose = tag.getTargetPoseCameraSpace();

                double distanceMeters = Math.hypot(pose.getPosition().x, pose.getPosition().z);
                distanceInches = distanceMeters * 39.37;

                aprilTagDetected = true;
                telemetry.addData("AprilTag ID", tag.getFiducialId());
            } else {
                telemetry.addData("AprilTag", "Not Detected");
            }

            // ----------------------------------------
            // CALCULATE ODOMETRY DISTANCE
            // ----------------------------------------
            double odometryDistance = Math.hypot(
                    TurretSubsystem.TARGET_X - robotPose.x(),
                    TurretSubsystem.TARGET_Y - robotPose.y()
            );

            // ----------------------------------------
            // SELECT POWER MODE
            // ----------------------------------------

            // L3 = AprilTag automatic mode
            if (gamepad1.left_stick_button && !lastL3) {
                useAprilTagPower = true;
                useOdometryPower = false;
                outtakeManualMode = false;
            }
            lastL3 = gamepad1.left_stick_button;


            // R3 = Odometry automatic mode
            if (gamepad1.right_stick_button && !lastR3) {
                useAprilTagPower = false;
                useOdometryPower = true;
                outtakeManualMode = false;
            }
            lastR3 = gamepad1.right_stick_button;


            // B = Manual mode toggle
            if (gamepad1.b && !lastB) {
                outtakeManualMode = !outtakeManualMode;
            }
            lastB = gamepad1.b;


            // ----------------------------------------
            // AUTOMATIC POWER UPDATES
            // ----------------------------------------
            double selectedDistance = 0;
            boolean distanceAvailable = false;

            if (useAprilTagPower && aprilTagDetected) {
                selectedDistance = distanceInches;
                distanceAvailable = true;
            }
            else if (useOdometryPower) {
                selectedDistance = odometryDistance;
                distanceAvailable = true;
            }

            // Update power continuously in automatic mode
            if (!outtakeManualMode && distanceAvailable) {

                if (selectedDistance < 36) {
                    outtakePower = 0.58;
                }
                else if (selectedDistance < 42) {
                    outtakePower = 0.60;
                }
                else {
                    outtakePower = 0.62;
                }
            }

            // ----------------------------------------
            // MANUAL POWER SELECTION
            // ----------------------------------------
            if (outtakeManualMode) {

                if (gamepad1.dpad_down) {
                    outtakePower = 0.575;
                }
                else if (gamepad1.dpad_left) {
                    outtakePower = 0.60;
                }
                else if (gamepad1.dpad_up) {
                    outtakePower = 0.62;
                }
            }

            // ----------------------------------------
            // OUTTAKE CONTROLS / TOGGLE
            // ----------------------------------------
            boolean lb = gamepad1.left_bumper;

            if (lb && !lastLB) {
                outtakeToggle = !outtakeToggle;
            }

            lastLB = lb;

            if (outtakeToggle) {
                outtake.runOuttake(outtakePower);

            } else if (gamepad1.left_trigger > 0.1) {
                outtake.runOuttake(1.0);

            } else {
                outtake.stop();
            }

            // ----------------------------------------
            // FLOWER SCOOP TOGGLE
            // ----------------------------------------
            boolean xb = gamepad1.x;

            if (xb && !lastX) {
                flowerToggle = !flowerToggle;
            }
            lastX = xb;

            if (flowerToggle) {
                intake.flowerDown();
            }
            else {
                intake.flowerUp();
            }

            // ----------------------------------------
            // LAUNCH SERVO CONTROL
            // ----------------------------------------
            if (gamepad1.a) {
                outtake.openFeedServo();
            }
            else {
                outtake.closeFeedServo();
            }

            // ----------------------------------------
            // TURRET MODE TOGGLE
            // ----------------------------------------
            if (gamepad2.x && !xWasPressed) {
                manualMode = !manualMode;
            }
            xWasPressed = gamepad2.x;

            if (manualMode) {
                turret.manualControl(gamepad2.right_stick_x);
            } else {
                turret.update(robotPose);
            }

            // ----------------------------------------
            // POSE RESET
            // ----------------------------------------
            if (gamepad1.dpadRightWasPressed()) {
                //drive.updatePoseEstimate();
                follower.setPose(new Pose(136, 8, 0));
            }

            // ----------------------------------------
            // HOLONOMIC/MECANUM DRIVING CALCULATIONS
            // ----------------------------------------
            double denominator = Math.max(Math.abs(ly) + Math.abs(lx) + Math.abs(rx), 1.0);
            frontLeft.setPower((ly + lx + rx) / denominator);
            backLeft.setPower((ly - lx + rx) / denominator);
            frontRight.setPower((ly - lx - rx) / denominator);
            backRight.setPower((ly + lx - rx) / denominator);

            // ----------------------------------------
            // TELEMETRY
            // ----------------------------------------
            telemetry.addData("Power Mode",
                    outtakeManualMode ? "MANUAL" :
                            useAprilTagPower ? "APRILTAG AUTO" :
                            useOdometryPower ? "ODOMETRY AUTO" : "FIXED POWER");

            telemetry.addData("Selected Distance", "%.1f", selectedDistance);
            telemetry.addData("Outtake Power", outtakePower);
            telemetry.addLine("--- TURRET ---");
            telemetry.addData("Turret Mode", manualMode ? "MANUAL" : "AUTO");
            telemetry.addData("Robot X", robotPose.x());
            telemetry.addData("Robot Y", robotPose.y());
            telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
            telemetry.addData("Turret Encoder", turret.getCurrentPosition());
            telemetry.addData("Turret Target", turret.getTargetPosition());
            telemetry.addLine("--- POWER/VELOCITY ---");
            telemetry.addData("Intake Power (1.0 max)", intake.getPower());
            telemetry.addData("Outtake Power (1.0 max)", outtakePower);
            telemetry.addData("Outtake Velocity (2800 max)", outtake.getVelocity());
            telemetry.update();

            // FTC Dashboard telemetry for graphing
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("TargetVelocity", outtakePower * 6000 * 28 / 60);
            packet.put("Outtake Velocity", outtake.getVelocity());
            dashboard.sendTelemetryPacket(packet);
        }

        intake.stop();
        outtake.stop();
        turret.stop();
        limelight.stop();
    }
}