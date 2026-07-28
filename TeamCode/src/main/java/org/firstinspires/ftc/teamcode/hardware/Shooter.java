package org.firstinspires.ftc.teamcode.hardware;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Variables;

public class Shooter {

    private final DcMotorEx shooterLeft, shooterRight;
    private final Servo shooterAngleServo;

    private static final int CPR = 28;
    private static final int MAX_RPM = 6000;
    private static final int MAX_TICKS_PER_SEC = (MAX_RPM / 60) * CPR;

    private static final double VELOCITY_P = 50;
    private static final double VELOCITY_I = 0;
    private static final double VELOCITY_D = 0.001;
    private static final double VELOCITY_F = 11.7;

    private static final double SHOOTER_TOLERANCE_TICKS = 150.0;
    private static final long SHOOTER_STABLE_TIME_MS = 300;

    private static final double READY_TIMEOUT_S = 1.5;

    private double targetVelocity = 0.0;

    public Shooter(HardwareMap hardwareMap) {
        shooterAngleServo = hardwareMap.get(Servo.class, "shooterAngleServo");

        shooterLeft = hardwareMap.get(DcMotorEx.class, "shooterLeft");
        shooterRight = hardwareMap.get(DcMotorEx.class, "shooterRight");

        shooterLeft.setDirection(DcMotor.Direction.REVERSE);

        shooterLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterLeft.setVelocityPIDFCoefficients(VELOCITY_P, VELOCITY_I, VELOCITY_D, VELOCITY_F);

        shooterRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    private void setShooterVelocity(double speed01) {
        double clipped = Range.clip(speed01, 0.0, 1.0);
        targetVelocity = MAX_TICKS_PER_SEC * clipped;

        shooterLeft.setVelocity(targetVelocity);

        double power = targetVelocity / MAX_TICKS_PER_SEC;
        power = Range.clip(power, 0.0, 1.0);
        shooterRight.setPower(power);
    }

    private double getMeasuredVelocity() {
        return shooterLeft.getVelocity();
    }

    private boolean isInRange() {
        return targetVelocity > 0 &&
                Math.abs(getMeasuredVelocity() - targetVelocity) < SHOOTER_TOLERANCE_TICKS;
    }

    public boolean isShooterReady() {
        return isInRange();
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    private class ShooterSpinUp implements Action {
        private final double speed01;
        private final double anglePos;

        private boolean initialized = false;
        private boolean stableTimerStarted = false;

        private final ElapsedTime actionTimer = new ElapsedTime();
        private final ElapsedTime stableTimer = new ElapsedTime();

        ShooterSpinUp(double speed01, double anglePos) {
            this.speed01 = speed01;
            this.anglePos = anglePos;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!initialized) {
                shooterAngleServo.setPosition(anglePos);
                setShooterVelocity(speed01);

                actionTimer.reset();
                stableTimerStarted = false;
                initialized = true;
            }

            double measured = getMeasuredVelocity();

            packet.put("Shooter Target (ticks/s)", targetVelocity);
            packet.put("Shooter Measured (ticks/s)", measured);
            packet.put("Shooter Error (ticks/s)", targetVelocity - measured);
            packet.put("Shooter Ready", isInRange());

            if (isInRange()) {
                if (!stableTimerStarted) {
                    stableTimerStarted = true;
                    stableTimer.reset();
                }
                if (stableTimer.milliseconds() >= SHOOTER_STABLE_TIME_MS) {
                    return false;
                }
            } else {
                stableTimerStarted = false;
            }

            if (actionTimer.seconds() > READY_TIMEOUT_S) {
                return false;
            }

            return true;
        }
    }

    public Action ShooterOn() {
        return new ShooterSpinUp(Variables.shooterSpeedAuto, Variables.shooterAngleAuto);
    }

    public Action ShooterOnFar() {
        return new ShooterSpinUp(Variables.shooterSpeedFarAuto, Variables.shooterAngleFarAuto);
    }

    private class ShooterStop implements Action {
        private boolean initialized = false;

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!initialized) {
                shooterAngleServo.setPosition(0);

                targetVelocity = 0;
                shooterLeft.setVelocity(0);
                shooterRight.setPower(0);

                initialized = true;
            }
            return false;
        }
    }

    public Action ShooterOff() {
        return new ShooterStop();
    }
}