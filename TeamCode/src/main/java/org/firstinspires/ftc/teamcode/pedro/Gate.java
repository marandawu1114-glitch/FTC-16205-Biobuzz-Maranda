package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Gate {

    private Servo gate;
    public static final double CLOSED = 1.0;
    public static final double OPEN = 0.5;

    public Gate(HardwareMap hardwareMap) {
        gate = hardwareMap.get(Servo.class, "gate");
        gateClosed();
    }

    public void gateClosed() {
        gate.setPosition(CLOSED);
    }

    public void gateOpen() {
        gate.setPosition(OPEN);
    }

    public void toggle() {
        if (isDown()) {
            gateOpen();
        } else {
            gateClosed();
        }
    }

    public boolean isDown() {
        return Math.abs(gate.getPosition() - CLOSED) < 0.01;
    }
}