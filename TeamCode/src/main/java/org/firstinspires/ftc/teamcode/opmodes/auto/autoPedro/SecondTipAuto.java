package org.firstinspires.ftc.teamcode.opmodes.auto.autoPedro;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Coefs.FeedForwardCoefs;
import org.firstinspires.ftc.teamcode.util.Coefs.PIDCoefficents;
import org.firstinspires.ftc.teamcode.util.FeedForwardCalculate;
import org.firstinspires.ftc.teamcode.util.PIDCalculate;

import java.time.Instant;

@Autonomous
public class SecondTipAuto extends LinearOpMode {

    private Follower follower;
    DcMotorEx zov, bridge, sur;
    public static float kV = 1 /6000f, kS = 0.03f, tg = 3100, tgb = -500;
    public static float kPs=0.001125f, kDs=0.000006f, kIs=0;
    public static float kPb=0.001f, kDb=0, kIb=0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.6703, 132.9836, 90);
    private final Pose point1 = poseFactory.of(59.6256, 127.052, 89.5682);
    private final Pose path1Start = poseFactory.of(59.6256, 127.052, 90);
    private final Pose path1 = poseFactory.of(14.2744, 122.3488, 0);
    private final Pose path1Control1 = poseFactory.of(44.233, 109.6971, 0);
    PIDCoefficents pdb = new PIDCoefficents(kPb, kIb, kDb);
    PIDCalculate pdbc = new PIDCalculate(pdb);
    FeedForwardCoefs ff = new FeedForwardCoefs(kV, kS);
    FeedForwardCalculate ffc = new FeedForwardCalculate(ff);
    PIDCoefficents pds = new PIDCoefficents(kPs, kIs, kDs);
    PIDCalculate pdss = new PIDCalculate(pds);

    public Command ShooterON(){
        return instant(() ->{
                ffc.setTarget(tg);
                pdss.updateTarget(tg);
    });
    }
    public Command ShooterSTOP(){
        return instant(() ->{
            ffc.setTarget(0);
            pdss.updateTarget(0);
        });
    }
    public Command Zaxvat(){
        return  instant(() ->
                sur.setPower(0.16));
    }
    public Command NeZaxvat(){
        return  instant(()->
                sur.setPower(0));
    }
    public  Command RezinkiDo(){
        return instant(()->
                pdbc.updateTarget(tgb));
    }
    public Command Rezinkiposle(){
        return  instant(()->
                pdbc.updateTarget(0));
    }
    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitMs(15000),
                follow(follower, path1()),
                ShooterON(),
                waitMs(2000),
                parallel(
                        ShooterON(),
                        RezinkiDo(),
                        Zaxvat(),
                        waitMs(8000)
                ),
                ShooterSTOP(),
                Rezinkiposle(),
                NeZaxvat(),
                follow(follower, path2())

        );
    }

    @Override
    public void runOpMode() {
        zov = hardwareMap.get(DcMotorEx.class,"zov");
        bridge = hardwareMap.get(DcMotorEx.class,"bridge");
        sur = hardwareMap.get(DcMotorEx.class,"sur");
        zov.setDirection(DcMotorSimple.Direction.REVERSE);
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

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
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            pdss.updateCurrent((float) (zov.getVelocity()*60/28));
            double ffcc = ffc.calculate() + pdss.calculate();
            pdbc.updateCurrent((float) (bridge.getVelocity()*60/28/5));
            double bcc = pdbc.calculate();
            zov.setPower(ffcc);
            bridge.setPower(bcc);
            telemetry.update();
        }
    }
    public Path path1() {
        return Paths.line(start, point1).reverseTangent();
    }
    public Path path2() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
}

