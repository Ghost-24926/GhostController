package org.firstinspires.ftc.teamcode.opmodes.teleop;


import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.mechanisms.Base;
import org.firstinspires.ftc.teamcode.util.CalculateVelocity;
import org.firstinspires.ftc.teamcode.util.Matrix;
import org.firstinspires.ftc.teamcode.util.WheelVelocity;

@TeleOp
public class MainTeleOp extends LinearOpMode {

    private Base base = new Base();
    Matrix matrix = new Matrix(4, 1);
    GoBildaPinpointDriver pc;
    Servo lopata;
    int b = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        base.init(hardwareMap);
        pc = hardwareMap.get(GoBildaPinpointDriver.class, "pc");
        lopata = hardwareMap.get(Servo.class, "lopata");

        telemetry.addLine("ya gotov sosat'");
        telemetry.update();

        CalculateVelocity velocity = new CalculateVelocity(pc, 0.024, 0.025, 0.012, 1, -1);
        WheelVelocity wheelVelocity = new WheelVelocity(0.1675, 0.1225, 0.053);

        waitForStart();
        schedule(base.driveLol(gamepad1));
        lopata.setPosition(0);

        while (opModeIsActive()) {
            pc.update();
            Scheduler.execute();
            double vx = velocity.getVx();
            double vy = velocity.getVy();
            double vo = velocity.getOmega();

            matrix = wheelVelocity.omegasMat(vx, vy, vo);

            telemetry.addData("vx", vx);
            telemetry.addData("vy", vy);
            telemetry.addData("vo", vo);
            telemetry.addData("r", 1 / wheelVelocity.r);
            telemetry.update();
        }
    }
}