package org.firstinspires.ftc.teamcode.hardware;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;

@Config
public class AprilTagDetector {

    public static int PATTERN_PIPELINE_INDEX = 1;
    public static int APRILTAG_PIPELINE_INDEX = 0;

    public static volatile Integer lastTagId = null;
    public static volatile String lastPattern = null;

    // Tiny non-zero value when no tag is detected
    public static volatile Double lastTagTxDeg = 1e-9;

    private final Limelight3A limelight;
    private final Telemetry telemetry;

    public AprilTagDetector(Limelight3A limelight, Telemetry telemetry) {
        this.limelight = limelight;
        this.telemetry = telemetry;
    }

    public static String mapTagIdToPattern(int id) {
        switch (id) {
            case 21: return "GPP";
            case 22: return "PGP";
            case 23: return "PPG";
            default: return null;
        }
    }

    public Action switchToAprilTagPipeline() {
        return new SwitchPipelineOnceAction(APRILTAG_PIPELINE_INDEX);
    }

    public Action switchToPatternPipeline() {
        return new SwitchPipelineOnceAction(PATTERN_PIPELINE_INDEX);
    }

    private class SwitchPipelineOnceAction implements Action {
        private final int pipelineIndex;
        private boolean done = false;

        SwitchPipelineOnceAction(int pipelineIndex) {
            this.pipelineIndex = pipelineIndex;
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            if (!done) {
                limelight.setPollRateHz(100);
                limelight.pipelineSwitch(pipelineIndex);
                limelight.start();
                packet.put("pipelineSwitchedTo", pipelineIndex);
                telemetry.addData("Limelight pipeline", pipelineIndex);
                telemetry.update();
                done = true;
            }
            return false;
        }
    }

    public Action detectWithTimeout(double timeoutSeconds) {
        return new DetectOnceWithTimeoutAction(timeoutSeconds);
    }

    private class DetectOnceWithTimeoutAction implements Action {
        private final long timeoutMs;
        private long startTime = -1;

        DetectOnceWithTimeoutAction(double timeoutSeconds) {
            this.timeoutMs = (long)(timeoutSeconds * 1000);
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            if (startTime < 0) {
                startTime = System.currentTimeMillis();
                limelight.setPollRateHz(100);
                limelight.pipelineSwitch(PATTERN_PIPELINE_INDEX);
                limelight.start();
            }

            if (System.currentTimeMillis() - startTime >= timeoutMs) {
                telemetry.addLine("AprilTag detect TIMEOUT");
                telemetry.update();
                return false;
            }

            LLResult result = limelight.getLatestResult();
            if (result == null) return true;

            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            if (tags == null || tags.isEmpty()) return true;

            int id = tags.get(0).getFiducialId();
            String pattern = mapTagIdToPattern(id);

            if (pattern != null) {
                lastTagId = id;
                lastPattern = pattern;
                return false;
            }

            return true;
        }
    }

    public Action detectAprilTagAngleWithTimeout(double timeoutSeconds) {
        return new DetectAprilTagAngleWithTimeoutAction(timeoutSeconds);
    }

    private class DetectAprilTagAngleWithTimeoutAction implements Action {
        private final long timeoutMs;
        private long startTime = -1;

        DetectAprilTagAngleWithTimeoutAction(double timeoutSeconds) {
            this.timeoutMs = (long)(timeoutSeconds * 1000);
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            if (startTime < 0) {
                startTime = System.currentTimeMillis();
                limelight.setPollRateHz(100);
                limelight.pipelineSwitch(APRILTAG_PIPELINE_INDEX);
                limelight.start();
            }

            long elapsed = System.currentTimeMillis() - startTime;

            if (elapsed >= timeoutMs) {
                lastTagTxDeg = 1e-9;
                telemetry.addLine("AprilTag ANGLE detect TIMEOUT");
                telemetry.update();
                return false;
            }

            LLResult result = limelight.getLatestResult();
            if (result == null || !result.isValid()) {
                lastTagTxDeg = 1e-9;
                return true;
            }

            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            if (fiducials == null || fiducials.isEmpty()) {
                lastTagTxDeg = 1e-9;
                return true;
            }

            LLResultTypes.FiducialResult tag = fiducials.get(0);
            int id = tag.getFiducialId();
            double txDeg = tag.getTargetXDegrees();

            lastTagId = id;
            if (id == 24) {
                lastTagTxDeg = txDeg + 2;
            } else {
                lastTagTxDeg = txDeg - 2;
            }

            telemetry.addData("AprilTag ID", id);
            telemetry.addData("txDeg", "%.3f", txDeg);
            telemetry.update();

            return false;
        }
    }
}
