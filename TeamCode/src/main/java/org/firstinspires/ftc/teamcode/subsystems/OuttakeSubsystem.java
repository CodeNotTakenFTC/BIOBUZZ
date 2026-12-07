package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class OuttakeSubsystem {

    // Hardware
    private DcMotorEx outtakeMotor;
    private Servo feedServo;

    // Motor settings
    private static final double TICKS_PER_REV = 28.0;
    private static final double MAX_RPM = 6000.0;

    public static double P = 25.0;
    public static double I = 0.0;
    public static double D = 0.0;
    public static double F = 16.0;

    // Servo positions
    private static final double SERVO_OPEN = 0.0;
    private static final double SERVO_CLOSED = 0.16;

    public OuttakeSubsystem(HardwareMap hardwareMap) {

        // Map hardware
        outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake");
        feedServo = hardwareMap.get(Servo.class, "servo1");

        // Motor configuration
        outtakeMotor.setDirection(DcMotor.Direction.FORWARD);
        outtakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Apply PIDF coefficients
        updatePIDF();

        // Initial positions
        outtakeMotor.setVelocity(0);
        closeFeedServo();
    }

    // Automatically update PIDF when Dashboard values change
    public void updatePIDF() {

        PIDFCoefficients current = outtakeMotor.getPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER);

        if (current.p != P || current.i != I || current.d != D || current.f != F) {
            PIDFCoefficients coefficients = new PIDFCoefficients(P, I, D, F);
            outtakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, coefficients);
        }
    }

    // Run outtake using power from 0.0 to 1.0
    public void runOuttake(double power) {

        power = Math.max(0, Math.min(power, 1.0));

        double rpm = MAX_RPM * power;
        double ticksPerSecond = rpm * TICKS_PER_REV / 60.0;

        outtakeMotor.setVelocity(ticksPerSecond);
    }

    // Stop outtake motor
    public void stop() {
        outtakeMotor.setVelocity(0);
    }

    // Feed servo controls
    public void openFeedServo() {
        feedServo.setPosition(SERVO_OPEN);
    }

    public void closeFeedServo() {
        feedServo.setPosition(SERVO_CLOSED);
    }

    public double getVelocity() {
        return outtakeMotor.getVelocity();
    }
}