package org.firstinspires.ftc.teamcode.hardware;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Variables;

public class Intake {
    private DcMotorEx intakeMotor, transferMotor;
    private boolean intakeRunning = false;
    private int ballCount = 0;
    private boolean ballDetectedLastLoop = false;
    private final ColorSensor sensorColorFront;
    private final DistanceSensor sensorDistanceFront;
    private final ColorSensor sensorColorBack;
    private final DistanceSensor sensorDistanceBack;

    private static final double BALL_DISTANCE_F = 3.4;
    private static final double BALL_DISTANCE_B = 3.9;
    private static final double BALL_COOLDOWN_MS = 75;
    private static final double INTAKE_TIMEOUT_S = 2;

    private ElapsedTime ballCooldown = new ElapsedTime();

    public Intake(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        sensorColorFront = hardwareMap.get(ColorSensor.class, "colourSensorFront");
        sensorDistanceFront = hardwareMap.get(DistanceSensor.class, "colourSensorFront");

        sensorColorBack = hardwareMap.get(ColorSensor.class, "colourSensorBack");
        sensorDistanceBack = hardwareMap.get(DistanceSensor.class, "colourSensorBack");
    }

    public class IntakeOff implements Action {
        private boolean initialized = false;

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!initialized) {
                intakeMotor.setPower(0);
                transferMotor.setPower(0);
                initialized = true;
            }
            return false;
        }
    }

    public Action IntakeOff() {
        return new Intake.IntakeOff();
    }

    public class IntakeHolding implements Action {
        private boolean initialized = false;

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!initialized) {
                intakeMotor.setPower(0.9);
                transferMotor.setPower(0.4);
                initialized = true;
            }
            return false;
        }
    }

    public Action IntakeHolding() {
        return new Intake.IntakeHolding();
    }

    public class IntakeOn implements Action {
        private boolean initialized = false;
        private final ElapsedTime actionTimer = new ElapsedTime();

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!initialized) {
                intakeMotor.setPower(1);
                transferMotor.setPower(0.3);
                intakeRunning = true;
                ballCount = 0;
                ballDetectedLastLoop = false;
                ballCooldown.reset();
                actionTimer.reset();
                initialized = true;
            }

            double distance_F = sensorDistanceFront.getDistance(DistanceUnit.CM);
            double distance_B = sensorDistanceBack.getDistance(DistanceUnit.CM);

            if (intakeRunning) {
                boolean ballPresent = (distance_F < BALL_DISTANCE_F) || (distance_B < BALL_DISTANCE_B);

                /*if (ballPresent && !ballDetectedLastLoop &&
                        ballCooldown.milliseconds() > BALL_COOLDOWN_MS) {
                    ballCount++;
                    ballCooldown.reset();

                    if (ballCount >= 3) {
                        intakeMotor.setPower(0.3);
                        transferMotor.setPower(0);
                        intakeRunning = false;
                    }
                }

                ballDetectedLastLoop = ballPresent;*/
            }

            if (actionTimer.seconds() > INTAKE_TIMEOUT_S && intakeRunning) {
                intakeMotor.setPower(0);
                transferMotor.setPower(0);
                intakeRunning = false;
                packet.put("Intake Timeout Hit", true);
            }

            packet.put("Intake Distance F (cm)", distance_F);
            packet.put("Intake Distance B (cm)", distance_B);
            packet.put("Intake Threshold F (cm)", BALL_DISTANCE_F);
            packet.put("Intake Threshold B (cm)", BALL_DISTANCE_B);
            packet.put("Intake Ball Count", ballCount);
            packet.put("Intake Ball Detected Now", (distance_F < BALL_DISTANCE_F) || (distance_B < BALL_DISTANCE_B));
            packet.put("Intake Running", intakeRunning);

            return intakeRunning;
        }
    }

    public Action IntakeOn() {
        return new Intake.IntakeOn();
    }

    public class IntakeOn1 implements Action {
        private boolean initialized = false;
        private final ElapsedTime actionTimer = new ElapsedTime();

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!initialized) {
                intakeMotor.setPower(1);
                transferMotor.setPower(0.3);
                intakeRunning = true;
                ballCount = 0;
                ballDetectedLastLoop = false;
                ballCooldown.reset();
                actionTimer.reset();
                initialized = true;
            }

            double distance_F = sensorDistanceFront.getDistance(DistanceUnit.CM);
            double distance_B = sensorDistanceBack.getDistance(DistanceUnit.CM);

            if (intakeRunning) {
                boolean ballPresent = (distance_F < BALL_DISTANCE_F) || (distance_B < BALL_DISTANCE_B);

                if (ballPresent && !ballDetectedLastLoop &&
                        ballCooldown.milliseconds() > BALL_COOLDOWN_MS) {
                    ballCount++;
                    ballCooldown.reset();

                    if (ballCount >= 3) {
                        intakeMotor.setPower(0.3);
                        transferMotor.setPower(0);
                        intakeRunning = false;
                    }
                }

                ballDetectedLastLoop = ballPresent;
            }

            if (actionTimer.seconds() > 1 && intakeRunning) {
                intakeMotor.setPower(0);
                transferMotor.setPower(0);
                intakeRunning = false;
                packet.put("Intake Timeout Hit", true);
            }

            packet.put("Intake Distance F (cm)", distance_F);
            packet.put("Intake Distance B (cm)", distance_B);
            packet.put("Intake Threshold F (cm)", BALL_DISTANCE_F);
            packet.put("Intake Threshold B (cm)", BALL_DISTANCE_B);
            packet.put("Intake Ball Count", ballCount);
            packet.put("Intake Ball Detected Now", (distance_F < BALL_DISTANCE_F) || (distance_B < BALL_DISTANCE_B));
            packet.put("Intake Running", intakeRunning);

            return intakeRunning;
        }
    }

    public Action IntakeOn1() {
        return new Intake.IntakeOn1();
    }
    public class IntakeBack implements Action {
        private boolean initialized = false;

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (!initialized) {
                intakeMotor.setPower(-1);
                initialized = true;
            }
            return false;
        }
    }

    public Action IntakeBack() {
        return new Intake.IntakeBack();
    }

    public class preset implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            return false;
        }
    }

    public Action preset() {
        return new Intake.preset();
    }
}