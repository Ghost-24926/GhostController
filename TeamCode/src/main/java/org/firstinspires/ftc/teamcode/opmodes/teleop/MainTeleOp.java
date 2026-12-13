package org.firstinspires.ftc.teamcode.opmodes.teleop;


import static com.pedropathing.ivy.Scheduler.schedule;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.mechanisms.Base;
import org.firstinspires.ftc.teamcode.util.CalculateVelocity;
import org.firstinspires.ftc.teamcode.util.Coefs.FeedForwardCoefs;
import org.firstinspires.ftc.teamcode.util.Coefs.PIDCoefficents;
import org.firstinspires.ftc.teamcode.util.FeedForwardCalculate;
import org.firstinspires.ftc.teamcode.util.Matrix;
import org.firstinspires.ftc.teamcode.util.PIDCalculate;
import org.firstinspires.ftc.teamcode.util.WheelVelocity;
@Configurable
@TeleOp
public class MainTeleOp extends LinearOpMode {

    private Base base = new Base();
    Matrix matrix = new Matrix(4, 1);
    GoBildaPinpointDriver pc;
    Servo lopata;
    DcMotorEx siska, zov, kyskyskys, st;
    int b = 0, a = 0;
    public static float kV = 1 /6000f, kS = 0.03f;
    public static float kP=0.005f, kD=0, kI=0;

    FeedForwardCoefs ff = new FeedForwardCoefs(kV, kS);
    FeedForwardCalculate ffc = new FeedForwardCalculate(ff);
    PIDCoefficents pdc = new PIDCoefficents(kP, kI, kD);
    PIDCalculate pdcc = new PIDCalculate(pdc);

    @Override
    public void runOpMode() throws InterruptedException {
        base.init(hardwareMap);
        pc = hardwareMap.get(GoBildaPinpointDriver.class, "pc");
        zov = hardwareMap.get(DcMotorEx.class, "zov");
        siska = hardwareMap.get(DcMotorEx.class, "siska");
        kyskyskys = hardwareMap.get(DcMotorEx.class, "kyskyskys");
        st = hardwareMap.get(DcMotorEx.class, "st");
        zov.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addLine("ya gotov fidit'");
        telemetry.update();

        CalculateVelocity velocity = new CalculateVelocity(pc, 0.024, 0.025, 0.012, 1, -1);
        WheelVelocity wheelVelocity = new WheelVelocity(0.1675, 0.1225, 0.053);

        waitForStart();
        schedule(base.driveLol(gamepad1));

        while (opModeIsActive()) {

            pc.update();
            ff.setkS(kS);
            ff.setkV(kV);
            pdc.setkP(kP);
            pdc.setkD(kD);
            pdc.setkI(kI);
            ffc.updateFeedCoefs(ff);
            pdcc.updateCoefs(pdc);
            Scheduler.execute();
            if(a == 0){
                if(gamepad1.a){
                    ffc.setTarget(3200);
                    pdcc.updateTarget(3200);
                    a = 1;
                    sleep(300);
                }
            }else{
                if(gamepad1.a){
                    ffc.setTarget(0);
                    pdcc.updateTarget(0);
                    a = 0;
                    sleep(300);
                }
            }
            if (b == 0){
                if (gamepad1.b){
                    siska.setPower(0.6);
                    kyskyskys.setPower(0.6);
                    b = 1;
                    sleep(300);
                }
            }else{
                if(gamepad1.b){
                    siska.setPower(0);
                    kyskyskys.setPower(0);
                    b = 0;
                    sleep(300);
                }
            }
            if (gamepad1.b){
                st.setPower(1);
                sleep(300);
            }else {
                st.setPower(0);
                sleep(300);
            }
            double vx = velocity.getVx();
            double vy = velocity.getVy();
            double vo = velocity.getOmega();

            matrix = wheelVelocity.omegasMat(vx, vy, vo);
            pdcc.updateCurrent((float) (zov.getVelocity()*60/28));
            double ffcc = ffc.calculate() + pdcc.calculate();
            telemetry.addData("vx", vx);
            telemetry.addData("vy", vy);
            telemetry.addData("vo", vo);
            telemetry.addData("r", 1 / wheelVelocity.r);
            telemetry.addData("ff", zov.getVelocity()*60/28);
            telemetry.addData("ffc", ffcc);
            telemetry.update();
            zov.setPower(ffcc);
        }
    }
}