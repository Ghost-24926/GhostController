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
    DcMotorEx siska, zov, bridge, sur;
    int b = 0, a = 0;
    public static float kV = 1 /6000f, kS = 0.03f, tg = 0, tgb = 0, tgs = 0;
    public static float kPs=0.001125f, kDs=0.000006f, kIs=0;
    public static float kPb=0.001f, kDb=0, kIb=0;
    PIDCoefficents pdb = new PIDCoefficents(kPb, kIb, kDb);
    PIDCalculate pdbc = new PIDCalculate(pdb);
    FeedForwardCoefs ff = new FeedForwardCoefs(kV, kS);
    FeedForwardCalculate ffc = new FeedForwardCalculate(ff);
    PIDCoefficents pds = new PIDCoefficents(kPs, kIs, kDs);
    PIDCalculate pdss = new PIDCalculate(pds);

    @Override
    public void runOpMode() throws InterruptedException {
        base.init(hardwareMap);
        pc = hardwareMap.get(GoBildaPinpointDriver.class, "pc");
        zov = hardwareMap.get(DcMotorEx.class, "zov");
        siska = hardwareMap.get(DcMotorEx.class, "siska");
        bridge = hardwareMap.get(DcMotorEx.class, "bridge");
        sur = hardwareMap.get(DcMotorEx.class, "sur");
        zov.setDirection(DcMotorSimple.Direction.REVERSE);
        sur.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addLine("ya gotov fidit'");
        telemetry.update();

        waitForStart();
        schedule(base.driveLol(gamepad1));

        while (opModeIsActive()) {
//            pc.update();
            ff.setkS(kS);
            ff.setkV(kV);
            pds.setkD(kDs);
            pds.setkP(kPs);
            pds.setkI(kIs);
            ffc.updateFeedCoefs(ff);
            pdss.updateCoefs(pds);
            pdb.setkD(kDb);
            pdb.setkP(kPb);
            pdb.setkI(kIb);
            pdbc.updateCoefs(pdb);
            Scheduler.execute();
            if(a == 0){
                if(gamepad1.a){
                    tg = 3300;

                    a = 1;
                    sleep(200);
                }
            }else{
                if(gamepad1.a){
                    tg = 0;

                    a = 0;
                    sleep(200);
                }
            }
            if (b == 0){
                if (gamepad1.b){
                    tgb = -400;
                    tgs = (float) -0.6;
                    b = 1;
                    sleep(200);
                }
            }else{
                if(gamepad1.b){
                    tgb = 0;
                    tgs = 0;
                    b = 0;
                    sleep(300);
                }
            }
            if (gamepad1.y){
                sur.setPower(-0.16);
                sleep(300);
            }else {
                sur.setPower(0);
            }
            
//            double vx = velocity.getVx();
//            double vy = velocity.getVy();
//            double vo = velocity.getOmega();

//            matrix = wheelVelocity.omegasMat(vx, vy, vo);
            pdss.updateTarget(tg);
            ffc.setTarget(tg);
            pdbc.updateTarget(tgb);
            siska.setPower(tgs);
            pdbc.updateCurrent((float) (bridge.getVelocity()*60/28/5));
            pdss.updateCurrent((float) (zov.getVelocity()*60/28));
            double ffcc = ffc.calculate() + pdss.calculate();
            double bcc = pdbc.calculate();
//            telemetry.addData("vx", vx);
//            telemetry.addData("vy", vy);
//            telemetry.addData("vo", vo);
//            telemetry.addData("r", 1 / wheelVelocity.r);
            telemetry.addData("ff", zov.getVelocity()*60/28);
            telemetry.addData("ffc", ffcc);
            telemetry.addData("pdb", bridge.getVelocity()*60/28/5);
            telemetry.addData("bcc", bcc);
            telemetry.addData("tgb", tgb);
            telemetry.update();
            zov.setPower(ffcc);
            bridge.setPower(bcc);
        }
    }
}