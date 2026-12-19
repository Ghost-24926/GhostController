package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.mechanisms.Base;

@Autonomous
public class prekol extends LinearOpMode {
    private Base base = new Base();
    @Override
    public void runOpMode() throws InterruptedException {
        base.init(hardwareMap);
        waitForStart();
        if(opModeIsActive()){
            base.move(0.5,0,0);
            sleep(500);
            base.move(0, 0.01, 0);
            sleep(10);
            base.move(0,1,0);
            sleep(600);
            base.move(0,0.01,0);
            sleep(10);
            sleep(10000);
            base.move(0,-1,0);
            sleep(700);
            base.move(0,-.01,0);
            sleep(30000);
        }
    }
}
