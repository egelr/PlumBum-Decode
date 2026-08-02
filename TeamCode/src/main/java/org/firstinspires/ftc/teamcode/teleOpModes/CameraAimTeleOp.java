package org.firstinspires.ftc.teamcode.teleOpModes;

import com.arcrobotics.ftclib.drivebase.MecanumDrive;import com.arcrobotics.ftclib.hardware.motors.Motor;import com.qualcomm.hardware.limelightvision.LLResult;import com.qualcomm.hardware.limelightvision.LLResultTypes;import com.qualcomm.hardware.limelightvision.Limelight3A;import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.AnalogInput;import com.qualcomm.robotcore.hardware.ColorSensor;import com.qualcomm.robotcore.hardware.DistanceSensor;import com.qualcomm.robotcore.hardware.DcMotor;import com.qualcomm.robotcore.hardware.DcMotorEx;import com.qualcomm.robotcore.hardware.Servo;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;import org.firstinspires.ftc.teamcode.Variables;

import java.util.List;

@TeleOp(name = "CameraAimTeleOp")
public class CameraAimTeleOp extends LinearOpMode {

    // ----------------------------- DRIVETRAIN -----------------------------
    private Motor fL, fR, bL, bR;
    private Motor intakeMotor, transferMotor;
    public double drive_speed = 1;

    // ----------------------------- SHOOTER -----------------------------
    private DcMotorEx shooterLeft, shooterRight;
    private Servo shooterAngleServo, armServo;
    private double shooterAnglePos = 0.0;
    private double temp = 0;
    private static final int CPR = 28;
    private static final int MAX_RPM = 6000;
    private static final int MAX_TICKS_PER_SEC = (MAX_RPM / 60) * CPR;
    private double targetVelocity = 0;
    private boolean lastShootAllPressed = false;

    private final double SHOOTER_TOLERANCE_TICKS = 150.0;
    private final long SHOOTER_STABLE_TIME_MS = 300;
    private final ElapsedTime shooterStableTimer = new ElapsedTime();
    private final ElapsedTime intakeWork = new ElapsedTime();

    private boolean shooterSpeedInRange = false;
    private boolean shooterReady = false;

    private static final double OUTTAKE_INTAKE_POWER = 0.9;
    private boolean intakeWasEnabledBeforeShootAll = false;

    // ----------------------------- ARM AUTO OPEN/CLOSE -----------------------------
    private static final double ARM_OPEN_POS = 0.51;
    private static final double ARM_CLOSED_POS = 0.41;
    private static final double ARM_AUTO_CLOSE_DELAY_S = 2.0;
    private final ElapsedTime armAutoTimer = new ElapsedTime();
    private boolean armAutoClosePending = false;

    // ----------------------------- SENSORS -----------------------------
    private ColorSensor sensorColorFront, sensorColorBack;
    private DistanceSensor sensorDistanceFront, sensorDistanceBack;

    private int ball1 = -1, ball2 = -1, ball3 = -1;
    private boolean far = false;

    private boolean lastBallPresent = false;
    private boolean intakeEnabled = false;
    private int ballCount = 0;
    private boolean ballDetectedLastLoop = false;
    private final ElapsedTime ballCooldown = new ElapsedTime();
    private static final double BALL_DISTANCE_F = 3.4;
    private static final double BALL_DISTANCE_B = 4.1;

    private static final double BALL_COOLDOWN_MS = 100;
    private boolean intakeRunning = false;
    private final ElapsedTime ballTimer = new ElapsedTime();
    private final ElapsedTime ballStuckTimer = new ElapsedTime();
    private boolean ballCurrentlySeen = false;
    private static final double BALL_STUCK_TIME = 500;
    private String sorterMoveError = "";
    private double shooterSpeedFar = 0.68; //0.8


// ----------------------------- KICKER STATE MACHINE ----------------------------

    private boolean shootAllRunning = false;
    private int shootAllStep = 0;

    // ----------------------------- TURRET + LIMELIGHT (EXACT LIKE YOUR EXAMPLE) -----------------------------
    private Servo turretServo1, turretServo2;
    private Limelight3A limelight;

    // turretDeg = servoDeg * (35/84)  => servoDeg = turretDeg / (35/84)
    private static final double GEAR_RATIO =  (35.0 / 84.0) * 2;

    private static final double DIR = -1.0; //reversed

    private static final int TARGET_TAG_ID = -1; // -1 = first seen

    // Vision telemetry
    private boolean tagVisible = false;
    private int currentTagId = -1;
    private double lastTx = 0.0;
    private double lastArea = 0.0;
// ----------------------------- PATTERN SHOOT -----------------------------

    private boolean lastDpadUp = false;
    private boolean lastDpadLeft = false;
    private boolean lastDpadDown = false;

    @Override
    public void runOpMode() throws InterruptedException {

        // ----------------------------- DRIVETRAIN -----------------------------
        fL = new Motor(hardwareMap, "leftFront", Motor.GoBILDA.RPM_435);
        fR = new Motor(hardwareMap, "rightFront", Motor.GoBILDA.RPM_435);
        bL = new Motor(hardwareMap, "leftBack", Motor.GoBILDA.RPM_435);
        bR = new Motor(hardwareMap, "rightBack", Motor.GoBILDA.RPM_435);

        fL.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        fR.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        bL.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        bR.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        MecanumDrive drive = new MecanumDrive(fL, fR, bL, bR);

        // ----------------------------- INTAKE + SHOOTER -----------------------------
        intakeMotor = new Motor(hardwareMap, "intakeMotor", Motor.GoBILDA.RPM_435);
        transferMotor = new Motor(hardwareMap, "transferMotor", Motor.GoBILDA.RPM_1150);


        shooterLeft = hardwareMap.get(DcMotorEx.class, "shooterLeft");
        shooterRight = hardwareMap.get(DcMotorEx.class, "shooterRight");

        shooterLeft.setDirection(DcMotor.Direction.REVERSE);
        shooterLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterLeft.setVelocityPIDFCoefficients(50, 0, 0.001, 11.7);

        shooterRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterAngleServo = hardwareMap.get(Servo.class, "shooterAngleServo");
        armServo = hardwareMap.get(Servo.class, "armServo");


        // ----------------------------- SORTER + KICKER -----------------------------

        sensorColorFront = hardwareMap.get(ColorSensor.class, "colourSensorFront");
        sensorDistanceFront = hardwareMap.get(DistanceSensor.class, "colourSensorFront");

        sensorColorBack = hardwareMap.get(ColorSensor.class, "colourSensorBack");
        sensorDistanceBack = hardwareMap.get(DistanceSensor.class, "colourSensorBack");

    /*requestSorterMoveToIndexIntake(1);

    kickerTopServo.setPosition(0.99);
    kickerBottomServo.setPosition(0.99);*/

        ballTimer.reset();
        shooterStableTimer.reset();

        // ----------------------------- TURRET -----------------------------
        turretServo1 = hardwareMap.get(Servo.class, "turretServo1");
        turretServo2 = hardwareMap.get(Servo.class, "turretServo2");


        // ----------------------------- LIMELIGHT -----------------------------
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        telemetry.setMsTransmissionInterval(11);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.addLine("Ready!");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // ----------------------------- DRIVETRAIN -----------------------------
            drive.driveRobotCentric(
                    -gamepad1.left_stick_x * drive_speed,
                    gamepad1.left_stick_y * drive_speed,
                    -gamepad1.right_stick_x * drive_speed,
                    false
            );
            drive_speed = (gamepad1.right_trigger > 0.5) ? 0.45 : 1.0;

            if (gamepad1.left_trigger > 0.5 && gamepad1.dpad_right) {
                aimAtTagSnap_ExactlyLikeExample();
            }

            // ----------------------------- INTAKE -----------------------------
            if (!shootAllRunning) {
                if (gamepad1.triangle) {
                    intakeMotor.set(1);
                    transferMotor.set(0.3);
                    intakeRunning = true;
                    ballCount = 0;
                    ballDetectedLastLoop = false;
                    ballCooldown.reset();
                }
                if (gamepad1.cross) {
                    intakeMotor.set(0);
                    transferMotor.set(0);
                    intakeRunning = false;
                }
                if (gamepad1.left_bumper) {
                    intakeMotor.set(-1);
                }
                if (gamepad1.right_bumper) {
                    intakeMotor.set(0.3);
                }
            }

            if (intakeRunning) {
                double distance_F = sensorDistanceFront.getDistance(DistanceUnit.CM);
                double distance_B = sensorDistanceBack.getDistance(DistanceUnit.CM);

                boolean ballPresent = (distance_F < BALL_DISTANCE_F) ||(distance_B < BALL_DISTANCE_B);

                if (ballPresent && !ballDetectedLastLoop &&
                        ballCooldown.milliseconds() > BALL_COOLDOWN_MS) {

                    ballCount++;
                    ballCooldown.reset();
                    telemetry.addData("Ball count", ballCount);
                    telemetry.update();

                    if (ballCount >= 3) {
                        intakeWork.reset();
                        intakeMotor.set(0);
                        transferMotor.set(0);
                        intakeRunning = false;
                    }
                }

                if (ballPresent) {
                    if (!ballCurrentlySeen) {
                        ballCurrentlySeen = true;
                        ballStuckTimer.reset();
                    } else if (ballStuckTimer.milliseconds() >= BALL_STUCK_TIME) {
                        intakeMotor.set(0);
                        transferMotor.set(0);
                        intakeRunning = false;
                    }
                } else {
                    ballCurrentlySeen = false;
                }

                ballDetectedLastLoop = ballPresent;
            }

            if (gamepad1.share){
                turretServo1.setPosition(0.95);
                turretServo2.setPosition(0.95);
            }
            if (gamepad1.options){
                turretServo1.setPosition(0.07);
                turretServo2.setPosition(0.07);
            }

            // ----------------------------- SHOOT ALL -----------------------------

            boolean shootAllPressed =
                    gamepad1.dpad_right && gamepad1.left_trigger < 0.5;

            if (shootAllPressed && !lastShootAllPressed) {

                aimAtTagSnap_ExactlyLikeExample();

                transferMotor.set(0.5);
                intakeMotor.set(OUTTAKE_INTAKE_POWER);

                armServo.setPosition(ARM_OPEN_POS);
                armAutoTimer.reset();
                armAutoClosePending = true;
            }

            lastShootAllPressed = shootAllPressed;

            if (armAutoClosePending && armAutoTimer.seconds() >= ARM_AUTO_CLOSE_DELAY_S) {
                armServo.setPosition(ARM_CLOSED_POS);
                armAutoClosePending = false;
                intakeRunning = true;
            }

            if (gamepad1.dpad_left){
                armServo.setPosition(0.41);
                armAutoClosePending = false;
            }

            if (gamepad1.dpad_down){
                shooterSpeedFar = shooterSpeedFar - 0.01;
            }
            if (gamepad1.dpad_up){
                shooterSpeedFar = shooterSpeedFar + 0.01;
            }

            // ----------------------------- PATTERN BUTTONS -----------------------------
            boolean up = gamepad1.dpad_up;
            boolean left = gamepad1.dpad_left;
            boolean down = gamepad1.dpad_down;

            lastDpadUp = up;
            lastDpadLeft = left;
            lastDpadDown = down;



            // ----------------------------- SHOOTER -----------------------------
            if (gamepad1.square) {
                targetVelocity = MAX_TICKS_PER_SEC * Variables.shooterSpeedMid;
                shooterAnglePos = Variables.shooterAngleMid;
                shooterAngleServo.setPosition(shooterAnglePos);
                far = false;
            }
            if (gamepad1.circle) {
                targetVelocity = MAX_TICKS_PER_SEC * shooterSpeedFar;
                shooterAnglePos = Variables.shooterAngleFar;
                shooterAngleServo.setPosition(shooterAnglePos);
                far = true;
            }


            if (gamepad1.guide) {
                targetVelocity = 0;
                shooterAnglePos = 0;
                shooterAngleServo.setPosition(shooterAnglePos);
                turretServo1.setPosition(0.52);
                turretServo2.setPosition(0.52);
                shooterSpeedFar = 0.68;
            }

            targetVelocity = Math.max(0, Math.min(MAX_TICKS_PER_SEC, targetVelocity));
            shooterLeft.setVelocity(targetVelocity);

            double power = targetVelocity / MAX_TICKS_PER_SEC;
            power = Math.max(0, Math.min(1, power));
            shooterRight.setPower(power);

            double measuredVel = shooterLeft.getVelocity();

            if (targetVelocity > 0 && Math.abs(measuredVel - targetVelocity) < SHOOTER_TOLERANCE_TICKS) {
                if (!shooterSpeedInRange) {
                    shooterSpeedInRange = true;
                    shooterStableTimer.reset();
                }
                shooterReady = shooterStableTimer.milliseconds() >= SHOOTER_STABLE_TIME_MS;
            } else {
                shooterSpeedInRange = false;
                shooterReady = false;
            }

            // ----------------------------- SORTER/KICKER UPDATES ----------------------------

            // ----------------------------- BALL DETECTION -----------------------------

            telemetry.addData("TargetVel", targetVelocity);
            telemetry.addData("MeasuredVel", measuredVel);
            telemetry.addData("ShooterReady", shooterReady);

            telemetry.addData("ArmAutoClosePending", armAutoClosePending);
            telemetry.addData("ArmAutoTimer (s)", armAutoTimer.seconds());


            telemetry.addData("ShootAllRunning", shootAllRunning);
            telemetry.addData("ShootAllStep", shootAllStep);

            telemetry.addData("TagVisible", tagVisible);
            telemetry.addData("TagID", currentTagId);
            telemetry.addData("tx", "%.2f", lastTx);
            telemetry.addData("area", "%.4f", lastArea);

            double distance_F = sensorDistanceFront.getDistance(DistanceUnit.CM);
            double distance_B = sensorDistanceBack.getDistance(DistanceUnit.CM);

            telemetry.addData("Dist Front (cm)", "%.2f", distance_F);
            telemetry.addData("Dist Back  (cm)", "%.2f", distance_B);

            if (!sorterMoveError.isEmpty()) telemetry.addLine("ERR: " + sorterMoveError);

            telemetry.update();
        }
    }

// ----------------------------- TURRET AIM (EXACT LIKE YOUR EXAMPLE) -----------------------------

    private void aimAtTagSnap_ExactlyLikeExample() {

        tagVisible = false;
        currentTagId = -1;
        lastTx = 0.0;
        lastArea = 0.0;

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            // same behavior: just return
            return;
        }

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) {
            return;
        }

        // Pick tag EXACTLY like your example
        LLResultTypes.FiducialResult tag = null;
        if (TARGET_TAG_ID < 0) {
            tag = fiducials.get(0);
        } else {
            for (LLResultTypes.FiducialResult f : fiducials) {
                if (f != null && f.getFiducialId() == TARGET_TAG_ID) {
                    tag = f;
                    break;
                }
            }
        }

        if (tag == null) {
            return;
        }

        tagVisible = true;
        currentTagId = tag.getFiducialId();

        // Horizontal angle error to tag (degrees). Want tx -> 0 when centered.
        double txDeg = tag.getTargetXDegrees();
        lastTx = txDeg;
        lastArea = tag.getTargetArea();

        // Convert txDeg into a turret correction (EXACT)
        double turretDeg = (-txDeg) * 0.20 * DIR;
        int tagid = tag.getFiducialId();
        if (tagid == 20 && far == false) turretDeg -= 3;
        if (tagid == 24 && far == false) turretDeg += 3;
        if (tagid == 20 && far == true) turretDeg -= 2;
        if (tagid == 24 && far == true) turretDeg += 2;


        // turretDeg -> servoDeg using gear ratio (EXACT)
        double servoDeg = turretDeg / GEAR_RATIO / 360.0;

        // 360° servo: degrees -> position 0..1 (EXACT)
        double servoPos = turretServo1.getPosition() + servoDeg;

        turretServo1.setPosition(servoPos);
        turretServo2.setPosition(servoPos);
    }

}
