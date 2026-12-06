package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;import com.acmerobotics.dashboard.FtcDashboard;

import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Config
@TeleOp(name="MAIN_MAIN_V3", group="MAIN")
public class MAIN_MAIN_V3_sairam extends LinearOpMode {

    private static final double PULLEY_RATIO = 1.0;
    private double outtakePower = 0.575 * PULLEY_RATIO;

    public static double NOMINAL_VOLTAGE = 12.5;
    public static double FLIGHT_TIME_PER_INCH = 0.008;
    public static double[] DISTANCES = {36.0, 42.0, 54.0, 66.0};
    public static double[] POWERS    = {0.48, 0.50, 0.54, 0.59};

    // Power calculation flags
    private boolean useOdometryPower = false;
    private boolean outtakeManualMode = true;

    // Intake and outtake and flower toggle flags
    private boolean intakeToggle = false;
    private boolean lastRB = false;
    private boolean outtakeToggle = false;
    private boolean lastLB = false;
    private boolean flowerToggle = false;
    private boolean lastX = false;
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
        VoltageSensor voltageSensor = hardwareMap.voltageSensor.iterator().next();

        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        OuttakeSubsystem outtake = new OuttakeSubsystem(hardwareMap);

        Pose startPose = new Pose(16, 100, 0); // TODO must match end of AUTO
        TurretSubsystem turret = new TurretSubsystem(hardwareMap, false);

        // Motor Directions
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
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

        // Pedro
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        ElapsedTime loopTimer = new ElapsedTime();
        Pose lastPose = startPose;

        waitForStart();
        loopTimer.reset();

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

            double dt = loopTimer.seconds();
            loopTimer.reset();
            double vx = (dt > 0.0001) ? (robotPose.x() - lastPose.x()) / dt : 0.0;
            double vy = (dt > 0.0001) ? (robotPose.y() - lastPose.y()) / dt : 0.0;
            lastPose = robotPose;

            // ----------------------------------------
            // CALCULATE ODOMETRY DISTANCE
            // ----------------------------------------
            double rawDistance = Math.hypot(
                    TurretSubsystem.TARGET_X - robotPose.x(),
                    TurretSubsystem.TARGET_Y - robotPose.y()
            );

            double timeOfFlight = rawDistance * FLIGHT_TIME_PER_INCH;
            double leadOffsetX = vx * timeOfFlight;
            double leadOffsetY = vy * timeOfFlight;

            double virtualTargetX = TurretSubsystem.TARGET_X - leadOffsetX;
            double virtualTargetY = TurretSubsystem.TARGET_Y - leadOffsetY;

            double odometryDistance = Math.hypot(
                    virtualTargetX - robotPose.x(),
                    virtualTargetY - robotPose.y()
            );

            // ----------------------------------------
            // SELECT POWER MODE
            // ----------------------------------------

            // R3 = Odometry automatic mode
            if (gamepad1.right_stick_button && !lastR3) {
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

            if (useOdometryPower) {
                selectedDistance = odometryDistance;
                distanceAvailable = true;
            }

            double currentVoltage = voltageSensor.getVoltage();
            double voltageMultiplier = (currentVoltage > 5.0) ? (NOMINAL_VOLTAGE / currentVoltage) : 1.0;

            // Update power continuously in automatic mode
            if (!outtakeManualMode && distanceAvailable) {
                double basePower = interpolatePower(selectedDistance);
                outtakePower = Math.min(1.0, basePower * voltageMultiplier * PULLEY_RATIO);
            }

            // ----------------------------------------
            // MANUAL POWER SELECTION
            // ----------------------------------------
            if (outtakeManualMode) {

                if (gamepad1.dpad_down) {
                    outtakePower = 0.575 * PULLEY_RATIO;
                }
                else if (gamepad1.dpad_left) {
                    outtakePower = 0.60 * PULLEY_RATIO;
                }
                else if (gamepad1.dpad_up) {
                    outtakePower = 0.62 * PULLEY_RATIO;
                }
            }

            // ----------------------------------------
            // OUTTAKE CONTROLS / TOGGLE
            // ----------------------------------------
            outtake.updatePIDF();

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
                Pose virtualRobotPose = new Pose(
                        robotPose.x() + leadOffsetX,
                        robotPose.y() + leadOffsetY,
                        robotPose.heading()
                );
                turret.update(virtualRobotPose);
            }
// ----------------------------------------
// POSE RESET
// ----------------------------------------
            if (gamepad1.dpadRightWasPressed()) {
                Pose resetPose = new Pose(8, 136, Math.toRadians(0));
                follower.setPose(resetPose);
                lastPose = resetPose;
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
                            useOdometryPower ? "ODOMETRY AUTO" : "FIXED POWER");
            telemetry.addData("Battery Voltage", "%.2f V (x%.2f)", currentVoltage, voltageMultiplier);
            telemetry.addData("Raw / Effective Dist", "%.1f / %.1f in", rawDistance, selectedDistance);
            telemetry.addData("Outtake Power", "%.3f", outtakePower);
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
    private double interpolatePower(double distance) {
        if (distance <= DISTANCES[0]) {
            return POWERS[0];
        }
        int lastIdx = DISTANCES.length - 1;
        if (distance >= DISTANCES[lastIdx]) {
            return POWERS[lastIdx];
        }
        for (int i = 0; i < lastIdx; i++) {
            if (distance >= DISTANCES[i] && distance <= DISTANCES[i + 1]) {
                double slope = (POWERS[i + 1] - POWERS[i]) / (DISTANCES[i + 1] - DISTANCES[i]);
                return POWERS[i] + slope * (distance - DISTANCES[i]);
            }
        }
        return POWERS[0];
    }
}