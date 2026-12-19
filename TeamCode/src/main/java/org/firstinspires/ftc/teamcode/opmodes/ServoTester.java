package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "ServoTester")
public class ServoTester extends OpMode {

    private ServoImplEx servoKicker;
    private ServoImplEx servoStopper;

    // Start at midpoint (0.500 = 150 deg on a 300 deg servo)
    private double servo1Pos = 0.500;
    private double servo2Pos = 0.500;

    // Both servos start limp (PWM disabled) so neither can stall or overheat on init
    private boolean servo1Enabled = false;
    private boolean servo2Enabled = false;

    private static final double NUDGE_SPEED = 0.25; // Units per second (slow & safe)
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        servoKicker = hardwareMap.get(ServoImplEx.class, "servoKicker");
        servoStopper = hardwareMap.get(ServoImplEx.class, "servoStopper");

        // Unlock full 500-2500 us PWM range for goBILDA 300° Dual Mode Servos
        servoKicker.setPwmRange(new PwmControl.PwmRange(500, 2500));
        servoStopper.setPwmRange(new PwmControl.PwmRange(500, 2500));

        // Cut PWM power in init so nothing slams into the frame
        servoKicker.setPwmDisable();
        servoStopper.setPwmDisable();

        telemetry.addData("Status", "ServoTester Ready (Servos LIMP/SAFE)");
        telemetry.addData("Controls S2", "Triangle(Y)=Up | Circle(B)=Down | Square(X)=Kill PWM");
        telemetry.addData("Controls S1", "D-Pad Up=Up | D-Pad Down=Down | Cross(A)=Kill PWM");
        telemetry.update();
    }

    @Override
    public void start() {
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (dt <= 0.0 || dt > 0.2) dt = 0.01;

        // --- SERVO 2 CONTROLS (Triangle / Circle / Square) ---
        if (gamepad1.x) {
            servoStopper.setPwmDisable();
            servo2Enabled = false;
        } else if (gamepad1.y) {
            if (!servo2Enabled) {
                servoStopper.setPwmEnable();
                servo2Enabled = true;
            }
            servo2Pos = Range.clip(servo2Pos + (NUDGE_SPEED * dt), 0.0, 1.0);
            servoStopper.setPosition(servo2Pos);
        } else if (gamepad1.b) {
            if (!servo2Enabled) {
                servoStopper.setPwmEnable();
                servo2Enabled = true;
            }
            servo2Pos = Range.clip(servo2Pos - (NUDGE_SPEED * dt), 0.0, 1.0);
            servoStopper.setPosition(servo2Pos);
        }

        // --- SERVO 1 CONTROLS (D-Pad Up / D-Pad Down / Cross) ---
        if (gamepad1.a) {
            servoKicker.setPwmDisable();
            servo1Enabled = false;
        } else if (gamepad1.dpad_up) {
            if (!servo1Enabled) {
                servoKicker.setPwmEnable();
                servo1Enabled = true;
            }
            servo1Pos = Range.clip(servo1Pos + (NUDGE_SPEED * dt), 0.0, 1.0);
            servoKicker.setPosition(servo1Pos);
        } else if (gamepad1.dpad_down) {
            if (!servo1Enabled) {
                servoKicker.setPwmEnable();
                servo1Enabled = true;
            }
            servo1Pos = Range.clip(servo1Pos - (NUDGE_SPEED * dt), 0.0, 1.0);
            servoKicker.setPosition(servo1Pos);
        }

        // --- TELEMETRY ---
        telemetry.addData("Servo2 (Y/B, X=Kill)", "Enabled=%b | Pos=%.3f (%.0f°)",
                servo2Enabled, servo2Pos, servo2Pos * 300.0);
        telemetry.addData("Servo1 (Up/Dn, A=Kill)", "Enabled=%b | Pos=%.3f (%.0f°)",
                servo1Enabled, servo1Pos, servo1Pos * 300.0);
        telemetry.update();
    }
}
