package org.firstinspires.ftc.teamcode.hardware;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Variables;
public class Block {
    private Servo armServo;
    private ElapsedTime timer = new ElapsedTime();
    private boolean initialized = false;

    public Block(HardwareMap hardwareMap) {
        armServo = hardwareMap.get(Servo.class, "armServo");
    }

    public class closed implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            armServo.setPosition(0.41);
            return false;
        }
    }

    public Action closed() {
        return new Block.closed();
    }

    public class open implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            armServo.setPosition(0.51);
            return false;
        }
    }

    public Action open() {
        return new Block.open();
    }
}