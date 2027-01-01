package org.firstinspires.ftc.teamcode.opmodes.teleop;


import static com.pedropathing.ivy.Scheduler.schedule;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.Base;
import org.firstinspires.ftc.teamcode.mechanisms.Bridge;
import org.firstinspires.ftc.teamcode.mechanisms.Siska;
import org.firstinspires.ftc.teamcode.mechanisms.Sur;
import org.firstinspires.ftc.teamcode.mechanisms.Zov;
import org.firstinspires.ftc.teamcode.util.Coefs.FeedForwardCoefs;
import org.firstinspires.ftc.teamcode.util.Coefs.PIDCoefficents;
import org.firstinspires.ftc.teamcode.util.FeedForwardCalculate;
import org.firstinspires.ftc.teamcode.util.PIDCalculate;
@Configurable
@TeleOp
public class MainTeleOp extends LinearOpMode {

    private final Base base = new Base();
    private final Zov zov = new Zov();
    private final Siska siska = new Siska();
    private final Bridge bridge = new Bridge();
    private final Sur sur = new Sur();

    private double zovPower, bridgePower;

    int b = 0, a = 0, c = 0;
    public static float kV = 1 /6000f, kS = 0.03f, tg = 0, tgb = 0, tgs = 0, tgSur = 0;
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
        zov.init(hardwareMap);
        siska.init(hardwareMap);
        bridge.init(hardwareMap);
        sur.init(hardwareMap);

        telemetry.addLine("ya gotov fidit'");
        telemetry.update();

        waitForStart();
        schedule(base.driveLol(gamepad1));
        schedule(zov.run(() -> zovPower));
        schedule(siska.run(() -> tgs));
        schedule(bridge.run(() -> bridgePower));
        schedule(sur.run(() -> tgSur));

        while (opModeIsActive()) {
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
            if(a == 0){
                if(gamepad1.a){
                    tg = 2900;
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
                    tgb = -700;
                    tgs = (float) -0.8;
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
            if (c == 0){
                if (gamepad1.y){
                    tgSur = (float) -0.16;
                    c = 1;
                    sleep(200);
                }
            }else{
                if(gamepad1.y){
                    tgSur = 0;
                    c = 0;
                    sleep(300);
                }
            }
            pdss.updateTarget(tg);
            ffc.setTarget(tg);
            pdbc.updateTarget(tgb);
            pdbc.updateCurrent((float) (bridge.velocity()*60/28/5));
            pdss.updateCurrent((float) (zov.velocity()*60/28));
            double ffcc = ffc.calculate() + pdss.calculate();
            double bcc = pdbc.calculate();
            telemetry.addData("ff", zov.velocity()*60/28);
            telemetry.addData("ffc", ffcc);
            telemetry.addData("pdb", bridge.velocity()*60/28/5);
            telemetry.addData("bcc", bcc);
            telemetry.addData("tgb", tgb);
            telemetry.update();
            zovPower = ffcc;
            bridgePower = bcc;
            Scheduler.execute();
        }

        base.stop();
        zov.stop();
        siska.stop();
        bridge.stop();
        sur.stop();
    }
}

