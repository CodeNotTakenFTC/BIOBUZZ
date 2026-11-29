package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.HiveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Autonomous(name = "Auto_PedroTest")
public class Auto_PedroTest extends LinearOpMode {

    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;
    private TurretSubsystem turret;
    private HiveSubsystem hive;

    private final double outtakePower = 0.56;
    private final double chargeTime = 5500;
    private final double waitTime = 1200;
    private final double flowerWait = 1000;
    private final double limelightWait = 3000;

    private ElapsedTime autoTimer = new ElapsedTime();

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    private final Pose start = p.of(58, 8, 0);

    private final Pose garden = p.of(8, 8, 0);
    private final Pose gardenAway = p.of(16, 8, 0);
    private final Pose farShooting = p.of(58, 118, 270);
    private final Pose farFlowerControl = p.of(29, 114, 0);
    private final Pose farFlowerCollectInFront = p.of(48, 118, 270);
    private final Pose farFlowerCollect = p.of(48, 122, 270); //TODO 124-126 on real field
    private final Pose nearShooting = p.of(58, 15, 90);
    private final Pose nearToFarControl = p.of(68, 93, 0);
    private final Pose nearFlower = p.of(24, 48, 0);
    private final Pose flowerToFlowerControl = p.of(15, 97, 0);
    private final Pose nearFlowerCollect = p.of(12, 48, 0);
    private final Pose nearShootToParkControl = p.of(25, 34, 0);

    private final Pose park = p.of(12, 120, 0);


    public Path startToGarden() {
        return line(start, garden).linear(start, garden);
    }

    public Path gardenToAwayFromGarden() {
        return line(garden, gardenAway).linear(garden, gardenAway);
    }

    public Path gardenToFarShooting() {
        return curve(gardenAway, farFlowerControl, farShooting).linear(gardenAway, farShooting);
    }

    public Path farShootingToFarFlowerInFront() {
        return line(farShooting, farFlowerCollectInFront).linear(farShooting, farFlowerCollectInFront);
    }

    public Path farFlowerCollect() {
        return line(farFlowerCollectInFront, farFlowerCollect).linear(farFlowerCollectInFront, farFlowerCollect);
    }

    public Path farFlowerCollectToFarShooting() {
        return line(farFlowerCollect, farShooting).linear(farFlowerCollect, farShooting);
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

    public Path nearFlowerCollectToNearShooting() {
        return line(nearFlowerCollect, nearShooting).linear(nearFlowerCollect, nearShooting);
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
                //waitMs(100),
                follow(follower, gardenToAwayFromGarden()),
                //waitMs(100),
                follow(follower, gardenToFarShooting()),
                // SHOOT 4 IF CELL TIPPED
                shootPollen(),
                //scoreHive(),

                // COLLECT FROM FAR FLOWER
                instant(() -> intake.flowerDown()),
                follow(follower, farShootingToFarFlowerInFront()),
                follow(follower, farFlowerCollect()),
                waitMs(flowerWait),
                follow(follower, farFlowerCollectToFarShooting()),
                instant(() -> intake.flowerUp()),
                // SHOOT 4 IF CELL TIPPED - *TIP 2*
                shootPollen(),
                //scoreHive(),

                // DRIVE TO NEAR FLOWER, COLLECT, DRIVE TO FAR SHOOTING
                follow(follower, farShootingToNearFlower()),
                instant(() -> intake.flowerDown()),
                follow(follower, nearFlowerCollect()),
                waitMs(flowerWait),
                follow(follower, nearFlowerCollectToNearShooting()),
                instant(() -> intake.flowerUp()),
                //follow(follower, nearFlowerToFarShooting()),
                // SHOOT 4 IF CELL TIPPED - *TIP 2.5*
                shootPollen(),
                //scoreHive(),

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

        autoTimer.reset();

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