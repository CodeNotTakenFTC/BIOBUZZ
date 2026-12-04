
package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Disabled
@Autonomous(name = "Auto_V2_FSM", group = "Odometry Auto")
public class Auto_V2_FSM extends LinearOpMode {

    // -------------------------
    // SETTINGS
    // -------------------------

    private final double outtakePower = 0.56;

    private final double chargeTime = 5.5;
    private final double launchTime = 1.2;
    private final double waitTime = 0.5;

    // -------------------------
    // FSM STATES
    // -------------------------

    private enum AutoState {
        STARTUP,
        SHOOT_PRELOAD,
        COLLECT_GARDEN,
        SHOOT_FIRST,
        MOVE_NEAR_FLOWER,
        COLLECT_NEAR_FLOWER,
        MOVE_FAR_SHOOT,
        SHOOT_SECOND,
        COLLECT_FAR_FLOWER,
        SHOOT_THIRD,
        PARK,
        DONE
    }

    private AutoState currentState = AutoState.STARTUP;

    // -------------------------
    // TIMERS
    // -------------------------

    private final ElapsedTime stateTimer = new ElapsedTime();

    // -------------------------
    // PATH FOLLOWING
    // -------------------------

    private Action activePath = null;

    private boolean collectionPathStarted = false;

    // -------------------------
    // ROBOT SUBSYSTEMS
    // -------------------------

    private MecanumDrive drive;
    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;
    private TurretSubsystem turret;

    @Override
    public void runOpMode() {

        intake = new IntakeSubsystem(hardwareMap);
        outtake = new OuttakeSubsystem(hardwareMap);

        Pose2d beginPose = new Pose2d(66, -16, Math.toRadians(90));

        drive = new MecanumDrive(hardwareMap, beginPose);
        turret = new TurretSubsystem(hardwareMap, true);

        telemetry.addLine("FSM Autonomous Initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Start shooter
        outtake.runOuttake(outtakePower);

        stateTimer.reset();

        // -------------------------
        // MAIN FSM LOOP
        // -------------------------

        while (opModeIsActive() && currentState != AutoState.DONE) {

            // Update localization
            drive.updatePoseEstimate();

            // Keep turret aimed at field target
            turret.update(drive.localizer.getPose());

            TelemetryPacket packet = new TelemetryPacket();

            switch (currentState) {

                // -------------------------
                // STARTUP
                // -------------------------

                case STARTUP:

                    if (stateTimer.seconds() >= chargeTime) {

                        intake.intake();

                        changeState(AutoState.SHOOT_PRELOAD);
                        startShooting();
                    }

                    break;

                // -------------------------
                // SHOOT PRELOAD
                // -------------------------

                case SHOOT_PRELOAD:

                    if (shootingFinished()) {

                        startPath(buildGardenPath());

                        changeState(AutoState.COLLECT_GARDEN);
                    }

                    break;

                // -------------------------
                // COLLECT GARDEN
                // -------------------------

                case COLLECT_GARDEN:

                    if (updatePath(packet)) {

                        changeState(AutoState.SHOOT_FIRST);
                        startShooting();
                    }

                    break;

                // -------------------------
                // SHOOT FIRST
                // -------------------------

                case SHOOT_FIRST:

                    if (shootingFinished()) {

                        startPath(buildNearFlowerPath());

                        changeState(AutoState.MOVE_NEAR_FLOWER);
                    }

                    break;

                // -------------------------
                // MOVE NEAR FLOWER
                // -------------------------

                case MOVE_NEAR_FLOWER:

                    if (updatePath(packet)) {

                        intake.flowerDown();

                        collectionPathStarted = false;

                        changeState(AutoState.COLLECT_NEAR_FLOWER);
                    }

                    break;

                // -------------------------
                // COLLECT NEAR FLOWER
                // -------------------------

                case COLLECT_NEAR_FLOWER:

                    if (!collectionPathStarted) {

                        if (stateTimer.seconds() >= 0.2) {

                            startPath(buildNearCollectionPath());

                            collectionPathStarted = true;
                        }

                    } else if (updatePath(packet)) {

                        intake.flowerUp();

                        startPath(buildFarShootPath());

                        changeState(AutoState.MOVE_FAR_SHOOT);
                    }

                    break;

                // -------------------------
                // MOVE TO FAR SHOOTING SIDE
                // -------------------------

                case MOVE_FAR_SHOOT:

                    if (updatePath(packet)) {

                        changeState(AutoState.SHOOT_SECOND);
                        startShooting();
                    }

                    break;

                // -------------------------
                // SHOOT SECOND
                // -------------------------

                case SHOOT_SECOND:

                    if (shootingFinished()) {

                        intake.flowerDown();

                        collectionPathStarted = false;

                        changeState(AutoState.COLLECT_FAR_FLOWER);
                    }

                    break;

                // -------------------------
                // COLLECT FAR FLOWER
                // -------------------------

                case COLLECT_FAR_FLOWER:

                    if (!collectionPathStarted) {

                        if (stateTimer.seconds() >= 0.2) {

                            startPath(buildFarFlowerPath());

                            collectionPathStarted = true;
                        }

                    } else if (updatePath(packet)) {

                        intake.flowerUp();

                        changeState(AutoState.SHOOT_THIRD);
                        startShooting();
                    }

                    break;

                // -------------------------
                // SHOOT THIRD
                // -------------------------

                case SHOOT_THIRD:

                    if (shootingFinished()) {

                        startPath(buildParkPath());

                        changeState(AutoState.PARK);
                    }

                    break;

                // -------------------------
                // PARK
                // -------------------------

                case PARK:

                    if (updatePath(packet)) {

                        changeState(AutoState.DONE);
                    }

                    break;
            }

            // -------------------------
            // TELEMETRY
            // -------------------------

            telemetry.addData("FSM State", currentState);
            telemetry.addData("Robot X",
                    drive.localizer.getPose().position.x);
            telemetry.addData("Robot Y",
                    drive.localizer.getPose().position.y);
            telemetry.addData("Path Active", activePath != null);

            telemetry.update();

            idle();
        }
    }

    // =================================================
    // FSM HELPER METHODS
    // =================================================

    private void changeState(AutoState newState) {

        currentState = newState;

        stateTimer.reset();
    }

    private void startShooting() {

        outtake.openFeedServo();

        stateTimer.reset();
    }

    private boolean shootingFinished() {

        if (stateTimer.seconds() >= launchTime) {

            outtake.closeFeedServo();

            return true;
        }

        return false;
    }

    // =================================================
    // PATH HELPER METHODS
    // =================================================

    private void startPath(Action path) {

        activePath = path;
    }

    private boolean updatePath(TelemetryPacket packet) {

        if (activePath == null) {

            return true;
        }

        boolean running = activePath.run(packet);

        if (!running) {

            activePath = null;

            return true;
        }

        return false;
    }

    // =================================================
    // PATH DEFINITIONS
    // =================================================

    private Action buildGardenPath() {

        return drive.actionBuilder(drive.localizer.getPose())
                .strafeTo(new Vector2d(66, -64))
                .strafeTo(new Vector2d(66, -16))
                .build();
    }

    private Action buildNearFlowerPath() {

        return drive.actionBuilder(drive.localizer.getPose())
                .strafeTo(new Vector2d(24, -48))
                .build();
    }

    private Action buildNearCollectionPath() {

        return drive.actionBuilder(drive.localizer.getPose())
                .strafeTo(new Vector2d(24, -60))
                .waitSeconds(waitTime)
                .strafeTo(new Vector2d(24, -40))
                .build();
    }

    private Action buildFarShootPath() {

        return drive.actionBuilder(drive.localizer.getPose())
                .turnTo(Math.toRadians(0))
                .strafeTo(new Vector2d(-42, -30))
                .strafeTo(new Vector2d(-42, -16))
                .build();
    }

    private Action buildFarFlowerPath() {

        return drive.actionBuilder(drive.localizer.getPose())
                .strafeTo(new Vector2d(-54, -16))
                .waitSeconds(waitTime)
                .strafeTo(new Vector2d(-45, -16))
                .build();
    }

    private Action buildParkPath() {

        return drive.actionBuilder(drive.localizer.getPose())
                .strafeTo(new Vector2d(-40, -52))
                .build();
    }
}