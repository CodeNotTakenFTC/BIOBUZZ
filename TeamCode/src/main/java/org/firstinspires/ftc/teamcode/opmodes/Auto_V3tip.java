package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.HiveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Autonomous(name = "Auto_V3tip")
public class Auto_V3tip extends LinearOpMode {

    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;
    private TurretSubsystem turret;
    private HiveSubsystem hive;

    private final double PULLEY_RATIO = 1.0;
    private final double outtakePower = 0.565 * PULLEY_RATIO;
    private final double chargeTime = 4000;
    private final double waitTime = 800;
    private final double flowerWait = 500;
    private final double limelightWait = 500;

    private ElapsedTime pathTimer = new ElapsedTime();

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    private final Pose start = p.of(55, 8, 0);

    private final Pose garden = p.of(10, 8, 0);
    private final Pose gardenAway = p.of(16, 8, 0);
    private final Pose farShooting = p.of(58, 124, 270);
    private final Pose farFlowerControl = p.of(29, 114, 0);
    private final Pose farFlowerCollectInFront = p.of(52, 118, 270);
    private final Pose farFlowerCollect = p.of(50, 128, 270);
    private final Pose nearShooting = p.of(58, 15, 90);
    private final Pose nearToFarControl = p.of(76, 70, 0);
    private final Pose nearFlower = p.of(25, 48, 0);
    private final Pose flowerToFlowerControl = p.of(15, 97, 0);
    private final Pose nearFlowerCollect = p.of(15.5, 48, 0);
    private final Pose nearShootToParkControl = p.of(25, 34, 0);
    private final Pose alliancePickup = p.of(10, 120, 270);
    private final Pose alliancePickupStop = p.of(10, 110, 270);
    private final Pose allianceControl = p.of(25, 34, 0);

    private final Pose park = p.of(16, 100, 0);


    public Path startToGarden() {
        return line(start, garden).linear(start, garden);
    }

    public Path gardenToAwayFromGarden() {
        return line(garden, gardenAway).linear(garden, gardenAway);
    }

    public Path gardenAwayToFarShooting() {
        return curve(gardenAway, farFlowerControl, farShooting).linear(gardenAway, farShooting);
    }

    public Path farShootingToFarFlowerInFront() {
        return line(farShooting, farFlowerCollectInFront).linear(farShooting, farFlowerCollectInFront);
    }

    public Path farFlowerCollect() {
        return line(farFlowerCollectInFront, farFlowerCollect).linear(farFlowerCollectInFront, farFlowerCollect);
    }

    public Path farFlowerCollectToInFront() {
        return line(farFlowerCollect, farFlowerCollectInFront).linear(farFlowerCollect, farFlowerCollectInFront);
    }

    public Path farFlowerCollectToFarShooting() {
        return line(farFlowerCollectInFront, farShooting).linear(farFlowerCollectInFront, farShooting);
    }

    public Path farShootingToNearShooting() {
        return curve(farShooting, nearToFarControl, nearShooting).linear(farShooting, nearShooting);
    }

    public Path nearShootingToFarShooting() {
        return curve(nearShooting, nearToFarControl, farShooting).linear(nearShooting, farShooting);
    }

    public Path farShootingToNearFlower() {
        return curve(farShooting, flowerToFlowerControl, nearFlower).linear(farShooting, nearFlower);
    }

    public Path nearFlowerCollect() {
        return line(nearFlower, nearFlowerCollect).linear(nearFlower, nearFlowerCollect);
    }

    public Path nearFlowerCollectToNearFlower() {
        return line(nearFlowerCollect, nearFlower).linear(nearFlowerCollect, nearFlower);
    }

    public Path nearFlowerToNearShooting() {
        return line(nearFlower, nearShooting).linear(nearFlower, nearShooting);
    }

    public Path nearFlowerToFarShooting() {
        return curve(nearFlower, flowerToFlowerControl, farShooting).linear(nearFlower, farShooting);
    }

    public Path nearShootingToPark() {
        return curve(nearShooting, nearShootToParkControl, park).linear(nearShooting, park);
    }

    public Path farShootingToPark() {
        return line(farShooting, park).linear(farShooting, park);
    }

    public Path nearShootingToAlliancePickupStop() {
        return curve(nearShooting, allianceControl, alliancePickupStop).linear(nearShooting, alliancePickupStop);
    }

    public Path alliancePickupStopToAlliancePickup() {
        return line(alliancePickupStop, alliancePickup).linear(alliancePickupStop, alliancePickup);
    }

    public Path alliancePickupToNearShooting() {
        return curve(alliancePickup, allianceControl, nearShooting).linear(alliancePickup, nearShooting);
    }


    private Command autoRoutine() {
        return sequential(

                // CHARGING SEQUENCE
                instant(() -> outtake.runOuttake(outtakePower)),
                waitMs(chargeTime),
                instant(() -> intake.intake()),

                // SHOOT PRELOAD - *TIP 1*
                shootPollen(),

                // COLLECT GARDEN AND DRIVE TO FAR FLOWER
                follow(follower, startToGarden()),
                waitMs(100),
                follow(follower, gardenToAwayFromGarden()),
                waitMs(100),
                follow(follower, gardenAwayToFarShooting()),

                // SHOOT 4 *1.5*
                shootPollen(),
                //scoreHive(),

                // COLLECT FROM FAR FLOWER
                instant(() -> intake.flowerDown()),
                follow(follower, farShootingToFarFlowerInFront()),
                followWithTimeout(farFlowerCollect(), 500),
                waitMs(flowerWait),
                follow(follower, farFlowerCollectToInFront()),
                follow(follower, farFlowerCollectToFarShooting()),
                instant(() -> intake.flowerUp()),

                // SHOOT 4 IF CELL TIPPED - *TIP 2*
                shootPollen(),
                //scoreHive(),

                // DRIVE TO NEAR FLOWER, COLLECT, DRIVE TO NEAR SHOOTING
                follow(follower, farShootingToNearFlower()),
                instant(() -> intake.flowerDown()),
                waitMs(500),
                followWithTimeout(nearFlowerCollect(), 500),
                waitMs(flowerWait),
                follow(follower, nearFlowerCollectToNearFlower()),
                instant(() -> intake.flowerUp()),
                follow(follower, nearFlowerToNearShooting()),
                //follow(follower, nearFlowerToFarShooting()),

                // SHOOT 4 IF CELL TIPPED - *TIP 2.5*
                //shootPollen(),
                scoreHive(),

                follow(follower, nearShootingToAlliancePickupStop()),
                followWithTimeout(alliancePickupStopToAlliancePickup(), 500),
                waitMs(200),
                follow(follower, alliancePickupToNearShooting()),

                shootPollen(),

                // PARK
                follow(follower, nearShootingToPark())
                //follow(follower, farShootingToPark())
        );
    }

    private Command shootPollen() {
        return sequential(
                instant(() -> turret.update(follower.pose())),
                instant(() -> intake.intake()),
                waitUntil(() -> Math.abs(turret.getTargetPosition()
                        - turret.getCurrentPosition()) <= 10),
                instant(() -> outtake.openFeedServo()),
                waitMs(waitTime),
                instant(() -> outtake.closeFeedServo())
        );
    }

    private Command scoreHive() {
        return sequential(
                waitMs(limelightWait),
                conditional(
                        () -> hive.isCellReady(),
                        // Far is ready
                        shootPollen(),
                        // Far is not ready
                        sequential(
                                follow(follower, farShootingToNearShooting()),
                                waitMs(limelightWait),
                                conditional(
                                        () -> hive.isCellReady(),
                                        // Near is ready
                                        sequential(
                                                shootPollen(),
                                                follow(follower, nearShootingToFarShooting())),

                                        // Neither is ready
                                        sequential(
                                                follow(follower, nearShootingToFarShooting()),
                                                shootPollen()))))
        );
    }

    private Command followWithTimeout(Path path, double timeoutMs) {
        return sequential(
                instant(() -> pathTimer.reset()),

                follow(follower, path).until(
                        () -> pathTimer.milliseconds() >= timeoutMs
                ),

                instant(() -> {
                    if (follower.following()) {
                        follower.stop();
                    }
                })
        );
    }

    @Override
    public void runOpMode() {

        intake = new IntakeSubsystem(hardwareMap);
        outtake = new OuttakeSubsystem(hardwareMap);
        turret = new TurretSubsystem(hardwareMap, true);
        hive = new HiveSubsystem(hardwareMap);

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.addLine("Pedro Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        pathTimer.reset();

        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();

            turret.update(follower.pose());

            hive.update();

            Scheduler.execute();

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Follower Mode", follower.mode());
            telemetry.addData("Is Busy", follower.isBusy());
            telemetry.addData("Completion", follower.completion());
            telemetry.addData("Cell Ready", hive.isCellReady());
            telemetry.update();
        }
    }
}