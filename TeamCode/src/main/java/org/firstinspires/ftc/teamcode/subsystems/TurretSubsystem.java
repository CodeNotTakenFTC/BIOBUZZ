package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Config
public class TurretSubsystem {

    private final DcMotorEx turretMotor;
    private boolean manualDriving = false;

    // ==========================================
    // LIVE AIMING TELEMETRY
    // ==========================================
    private double currentDistance = 0;
    private double currentAngleOffset = 0;
    private double currentTargetAngle = 0;
    private double currentTurretAngle = 0;

    // ==========================================
    // FIELD TARGET (inches)
    // ==========================================
    public static double TARGET_X = 56;    //  0 RR  48 great for teleop
    public static double TARGET_Y = 62;    // -9 RR  62

    // ==========================================
    // MOTOR / GEARING
    // ==========================================
    private static final double TURRET_GEAR_RATIO = 2.75;
    private static final double MOTOR_OUTPUT_TICKS_PER_REV = 384.5;
    private static final double TICKS_PER_DEGREE = (MOTOR_OUTPUT_TICKS_PER_REV * TURRET_GEAR_RATIO) / 360.0;

    // ==========================================
    // TURRET LIMITS
    // ==========================================
    private static final double MIN_ANGLE = -179.0;
    private static final double MAX_ANGLE = 179.0;
    private static final double MAX_POWER = 1.0;

    // ==========================================
    // CONSTRUCTOR
    // ==========================================
    public TurretSubsystem(HardwareMap hardwareMap, boolean resetEncoder) {

        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if (resetEncoder) {
            turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }
        turretMotor.setTargetPosition(0);
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretMotor.setPower(0);
    }

    // ==========================================
    // UPDATE TURRET AIM
    // ==========================================
    
    // ROADRUNNER
    public void update(Pose2d robotPose) {

        // Difference between target and robot
        double deltaX = TARGET_X - robotPose.position.x;
        double deltaY = TARGET_Y - robotPose.position.y;

        // Field angle toward target
        double targetAngle = Math.atan2(deltaY, deltaX);

        // Convert to robot-relative angle
        double turretAngle = targetAngle - robotPose.heading.toDouble();

        // Normalize angle
        turretAngle = Math.atan2(Math.sin(turretAngle), Math.cos(turretAngle));

        // Convert radians to degrees
        double angleDegrees = Math.toDegrees(turretAngle);

        // Protect turret wiring
        angleDegrees = Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, angleDegrees));

        // Convert degrees to encoder ticks
        int targetTicks = (int) (angleDegrees * TICKS_PER_DEGREE);

        // Command motor
        turretMotor.setTargetPosition(targetTicks);
        turretMotor.setPower(MAX_POWER);
    }

    // PEDRO PATHING
    public void update(Pose robotPose) {
        double deltaX = TARGET_X - robotPose.x();
        double deltaY = TARGET_Y - robotPose.y();

        double targetAngle = Math.atan2(deltaY, deltaX);
        double turretAngle = targetAngle - robotPose.heading();

        turretAngle = Math.atan2(
                Math.sin(turretAngle),
                Math.cos(turretAngle)
        );

        double angleDegrees = Math.toDegrees(turretAngle);

        angleDegrees = Math.max(MIN_ANGLE,
                Math.min(MAX_ANGLE, angleDegrees));

        int targetTicks = (int) (angleDegrees * TICKS_PER_DEGREE);

        turretMotor.setTargetPosition(targetTicks);
        turretMotor.setPower(MAX_POWER);
    }

    public void manualControl(double stickInput) {

        // Dead zone prevents accidental movement.
        if (Math.abs(stickInput) > 0.08) {

            // Switch to manual motor control when needed.
            if (!manualDriving) {
                turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                manualDriving = true;
            }

            // Adjust power to control turret speed.
            turretMotor.setPower(-stickInput * 0.3);

        } else {

            // When the stick is released, capture the current position.
            if (manualDriving) {
                turretMotor.setPower(0);

                turretMotor.setTargetPosition(turretMotor.getCurrentPosition());

                turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                turretMotor.setPower(0.3);

                manualDriving = false;
            }
        }
    }

    // ==========================================
    // TELEMETRY HELPERS
    // ==========================================
    public int getCurrentPosition() {
        return turretMotor.getCurrentPosition();
    }

    public int getTargetPosition() {
        return turretMotor.getTargetPosition();
    }

    public void stop() {
        turretMotor.setPower(0);
    }

    public double getDistance() {
        return currentDistance;
    }

    public double getAngleOffset() {
        return currentAngleOffset;
    }

    public double getFieldTargetAngle() {
        return currentTargetAngle;
    }

    public double getCalculatedTurretAngle() {
        return currentTurretAngle;
    }
}