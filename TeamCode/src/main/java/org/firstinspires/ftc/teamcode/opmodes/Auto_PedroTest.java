package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Autonomous(name = "Auto_PedroTest")
public class Auto_PedroTest extends LinearOpMode {

    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;
    private TurretSubsystem turret;

    private final double outtakePower = 0.56;
    private final double chargeTime = 3000;
    private final double waitTime = 1200;
    private final double flowerWait = 500;

    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    private final Pose start = p.of(60, 8, 0);
    private final Pose garden = p.of(8, 8, 0);
    private final Pose farFlowerStart = p.of(8, 8, 0);
    private final Pose farFlower = p.of(46.5, 118.0, 270);
    private final Pose farFlowerControl1 = p.of(28.6439, 113.7405, 0);
    private final Pose farFlowerCollect = p.of(46.5, 124.0, 270);

    public Path startToGarden() {
        return line(start, garden).linear(start, garden);
    }

    public Path gardenToFarFlower() {
        return curve(farFlowerStart, farFlowerControl1, farFlower).linear(farFlowerStart, farFlower);
    }

    public Path farFlowerCollect() {
        return line(farFlower, farFlowerCollect).linear(farFlower, farFlowerCollect);
    }

    private Command autoRoutine() {
        return sequential(

                // CHARGING SEQUENCE
                instant(() -> outtake.runOuttake(outtakePower)),
                waitMs(chargeTime),
                instant(() -> intake.intake()),

                // SHOOT PRELOAD - TIP 1
                shootPollen(),

                // DRIVE TO FAR FLOWER
                follow(follower, startToGarden()),
                follow(follower, gardenToFarFlower()),
                // SHOOT 4
                shootPollen(),

                // COLLECT FROM FAR FLOWER
                instant(() -> intake.flowerDown()),
                waitMs(flowerWait),
                follow(follower, farFlowerCollect()),

                // SHOOT 4 - TIP 2
                shootPollen()

                // DRIVE TO NEAR FLOWER

                // PARK
        );
    }

    private Command shootPollen() {
        return sequential(
                //instant(() -> turret.update(follower.pose())),
                waitUntil(() -> Math.abs(turret.getTargetPosition()
                        - turret.getCurrentPosition()) <= 10),
                instant(() -> outtake.openFeedServo()),
                waitMs(waitTime),
                instant(() -> outtake.closeFeedServo())
        );
    }

    @Override
    public void runOpMode() {

        intake = new IntakeSubsystem(hardwareMap);
        outtake = new OuttakeSubsystem(hardwareMap);
        turret = new TurretSubsystem(hardwareMap, true);

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.addLine("Pedro Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();

            turret.update(follower.pose());

            Scheduler.execute();
            // add your other methods needed in the loop here

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Follower Mode", follower.mode());
            telemetry.update();
        }
    }
}