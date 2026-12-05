
package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Config
@TeleOp(name = "Outtake PIDF Tuner", group = "Testing")
public class OuttakePIDFTuner extends LinearOpMode {

    public static double P = 18.0;
    public static double I = 0.0;
    public static double D = 0.0;
    public static double F = 13.5;

    public static double TARGET_RPM = 3000.0;

    @Override
    public void runOpMode() {

        DcMotorEx outtake =
                hardwareMap.get(DcMotorEx.class, "outtake");

        outtake.setDirection(DcMotor.Direction.FORWARD);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // FTC Dashboard initialization
        FtcDashboard dashboard = FtcDashboard.getInstance();

        waitForStart();

        while (opModeIsActive()) {

            // Update PIDF when Dashboard values change
            PIDFCoefficients current =
                    outtake.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);

            if (current.p != P || current.i != I ||
                    current.d != D || current.f != F) {

                PIDFCoefficients coefficients =
                        new PIDFCoefficients(P, I, D, F);

                outtake.setPIDFCoefficients(
                        DcMotor.RunMode.RUN_USING_ENCODER,
                        coefficients);
            }

            // A = run, B = stop
            if (gamepad1.a) {
                outtake.setVelocity(TARGET_RPM * 28.0 / 60.0);
            }

            if (gamepad1.b) {
                outtake.setVelocity(0);
            }

            // Driver Station telemetry
            telemetry.addData("P", P);
            telemetry.addData("I", I);
            telemetry.addData("D", D);
            telemetry.addData("F", F);

            telemetry.addData("Actual P",
                    outtake.getPIDFCoefficients(
                            DcMotor.RunMode.RUN_USING_ENCODER).p);

            telemetry.addData("Actual RPM",
                    outtake.getVelocity() * 60.0 / 28.0);

            telemetry.update();

            // FTC Dashboard telemetry
            TelemetryPacket packet = new TelemetryPacket();

            packet.put("P", P);
            packet.put("I", I);
            packet.put("D", D);
            packet.put("F", F);

            packet.put("Target RPM", TARGET_RPM);
            packet.put("Actual RPM",
                    outtake.getVelocity() * 60.0 / 28.0);

            dashboard.sendTelemetryPacket(packet);
        }

        outtake.setVelocity(0);
    }
}
