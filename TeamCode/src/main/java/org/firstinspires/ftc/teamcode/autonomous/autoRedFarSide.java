package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.Actions;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.hardware.Intake;
import org.firstinspires.ftc.teamcode.hardware.Shooter;
import org.firstinspires.ftc.teamcode.hardware.Turret;
import org.firstinspires.ftc.teamcode.hardware.Block;
import org.firstinspires.ftc.teamcode.hardware.AprilTagDetector;

@Config
@Autonomous(name = "FAR RED side", group = "Autonomous")
public class autoRedFarSide extends LinearOpMode {

    // Fallback desired output pattern if no tag is mapped
    public static String TARGET_PATTERN = "PPG";

    // How long to scan for tags (ms)
    public static long DETECT_TIMEOUT_MS = 300;
    private double GEAR_RATIO = 0.833;//(35/84)*2;

    @Override
    public void runOpMode() {

        // -------------------- INITIAL POSE --------------------
        Pose2d initialPose = new Pose2d(0, 0, 0);

        // Road Runner drive
        MecanumDrive drive = new MecanumDrive(hardwareMap, initialPose);

        // Subsystems
        Shooter shooter = new Shooter(hardwareMap);
        Turret turret = new Turret(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Block block = new Block(hardwareMap);

        // -------------------- LIMELIGHT (WORKING-STYLE DETECTOR) --------------------
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        AprilTagDetector detector = new AprilTagDetector(limelight, telemetry);
        //detector.init(); // same as your old working setup: pollRate, pipelineSwitch, start

        // -------------------- TRAJECTORY (SIMPLE TEST) --------------------

        TrajectoryActionBuilder ballIntakeTrajectory = drive.actionBuilder(initialPose)
                .setReversed(false)
                .strafeToLinearHeading(new Vector2d(13, 25), Math.toRadians(0));
        TrajectoryActionBuilder ballIntakeTrajectory2 = ballIntakeTrajectory.endTrajectory().fresh()
                .setReversed(false)
                .lineToX(28);
        TrajectoryActionBuilder Shooting1Trajectory = ballIntakeTrajectory.endTrajectory().fresh()
                .setReversed(true)
                .strafeToLinearHeading(new Vector2d(2, 0), Math.toRadians(0));
        TrajectoryActionBuilder ballIntake2Trajectory = Shooting1Trajectory.endTrajectory().fresh()
                .setReversed(false)
                .lineToX(40)
                .lineToX(45);
        TrajectoryActionBuilder Shooting2Trajectory = ballIntake2Trajectory.endTrajectory().fresh()
                .setReversed(true)
                .strafeToLinearHeading(new Vector2d(5, 0), Math.toRadians(0));
        TrajectoryActionBuilder BallIntake3Trajectory = Shooting2Trajectory.endTrajectory().fresh()
                .setReversed(false)
                .strafeToLinearHeading(new Vector2d(45, 30), Math.toRadians(0));
        TrajectoryActionBuilder Shooting3Trajectory = BallIntake3Trajectory.endTrajectory().fresh()
                .setReversed(true)
                .strafeToLinearHeading(new Vector2d(5, 0), Math.toRadians(0));
        TrajectoryActionBuilder BallIntake4Trajectory = Shooting3Trajectory.endTrajectory().fresh()
                .setReversed(false)
                .lineToX(45)
                .waitSeconds(0.1)
                .lineToX(48);
        TrajectoryActionBuilder Shooting4Trajectory = BallIntake4Trajectory.endTrajectory().fresh()
                .setReversed(true)
                .strafeToLinearHeading(new Vector2d(5, 0), Math.toRadians(0));
        TrajectoryActionBuilder ParkingTrajectory = Shooting4Trajectory.endTrajectory().fresh()
                .setReversed(false)
                .lineToX(45);




        Action ballIntakeTrajectoryAction = ballIntakeTrajectory.build();
        Action ballIntakeTrajectory2Action = ballIntakeTrajectory2.build();
        Action Shooting1TrajectoryAction = Shooting1Trajectory.build();
        Action ballIntake2TrajectoryAction = ballIntake2Trajectory.build();
        Action Shooting2TrajectoryAction = Shooting2Trajectory.build();
        Action ballIntake3TrajectoryAction = BallIntake3Trajectory.build();
        Action Shooting3TrajectoryAction = Shooting3Trajectory.build();
        Action ballIntake4TrajectoryAction = BallIntake4Trajectory.build();
        Action Shooting4TrajectoryAction = Shooting4Trajectory.build();
        Action ParkingTrajectoryAction = ParkingTrajectory.build();




        // Preset transfer
        Actions.runBlocking(turret.rightFar());
        Actions.runBlocking(block.closed());

        // -------------------- INIT LOOP (PREVIEW) --------------------
        while (!isStarted() && !isStopRequested()) {
            //Integer previewId = detector.getTagIdFromLimelightOnce();
            //String previewPattern = AprilTagDetector.mapTagIdToPattern(previewId);

            //telemetry.addData("Preview Tag ID", previewId);
            //telemetry.addData("Preview Pattern (mapped)", previewPattern);
            telemetry.addData("Fallback Pattern", TARGET_PATTERN);

            // Also show globals (should be null in init unless you call detect)
            telemetry.addData("Global lastTagId", AprilTagDetector.lastTagId);
            telemetry.addData("Global lastPattern", AprilTagDetector.lastPattern);

            telemetry.update();
        }

        waitForStart();
        if (isStopRequested()) return;

        Actions.runBlocking(
                new SequentialAction(
                        shooter.ShooterOnFar(),
                        new SleepAction(0.5),
                        detector.switchToAprilTagPipeline(),
                        detector.detectAprilTagAngleWithTimeout(1.0),
                        turret.adjust(),
                        new SleepAction(0.4),
                        block.open(),
                        new SleepAction(0.2),
                        intake.IntakeHolding(),
                        new SleepAction(1.5),
                        new ParallelAction(
                                ballIntakeTrajectoryAction,
                                block.closed()
                        ),
                        new ParallelAction(
                                intake.IntakeOn1(),
                                ballIntakeTrajectory2Action
                        ),
                        new ParallelAction(
                                Shooting1TrajectoryAction,
                                turret.rightFar2()
                        ),
                        detector.detectAprilTagAngleWithTimeout(1.0),
                        turret.adjust(),
                        new SleepAction(0.4),
                        block.open(),
                        new SleepAction(0.2),
                        intake.IntakeHolding(),
                        new SleepAction(1.5),
                        block.closed(),
                        new ParallelAction(
                                intake.IntakeOn(),
                                ballIntake2TrajectoryAction
                        ),
                        new ParallelAction(
                                Shooting2TrajectoryAction,
                                turret.rightFar()
                                ),
        detector.detectAprilTagAngleWithTimeout(1.0),
                        turret.adjust(),
                        new SleepAction(0.4),
                        block.open(),
                        new SleepAction(0.2),
                        intake.IntakeHolding(),
                        new SleepAction(1.5),
                        block.closed(),
                        new ParallelAction(
                                intake.IntakeOn(),
                                ballIntake3TrajectoryAction
                        ),
                        new ParallelAction(
                                Shooting3TrajectoryAction,
                                turret.rightFar()
                        ),
                        detector.detectAprilTagAngleWithTimeout(1.0),
                        turret.adjust(),
                        new SleepAction(0.4),
                        block.open(),
                        new SleepAction(0.2),
                        intake.IntakeHolding(),
                        new SleepAction(1.5),
                        block.closed(),
                        new ParallelAction(
                                intake.IntakeOn(),
                                ballIntake4TrajectoryAction
                        ),
                        new ParallelAction(
                                Shooting4TrajectoryAction,
                                turret.rightFar()
                        ),
                        detector.detectAprilTagAngleWithTimeout(1.0),
                        turret.adjust(),
                        new SleepAction(0.4),
                        block.open(),
                        new SleepAction(0.3),
                        intake.IntakeHolding(),
                        new SleepAction(1.5),
                        block.closed(),
                        ParkingTrajectoryAction
                )
        );

        telemetry.addData("DONE", true);
        telemetry.addData("desired", AprilTagDetector.lastPattern);
        telemetry.addData("tag id", AprilTagDetector.lastTagId);
        telemetry.addData("angle", AprilTagDetector.lastTagTxDeg);
        double newang = AprilTagDetector.lastTagTxDeg / GEAR_RATIO / 360.0;
        telemetry.addData("servo pos", newang);

        telemetry.update();
    }
}
