package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmodes.motortest;

@TeleOp
public class motorTestDrive extends OpMode {

    motortest test = new motortest();

    @Override
    public void init() {
        motortest.init(hardwareMap);
    }

    @Override
    public void loop() {
        test.setMotorSpeed(0.5);
    }
}
