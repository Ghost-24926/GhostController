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

@Autonomous
public class FirstTipAuto extends LinearOpMode {

    private Follower follower;
    DcMotorEx zov, bridge, sur;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, -90);
    private final Pose point1 = poseFactory.of(55.991, 13.078, 270);
    private final Pose path2 = poseFactory.of(12.1495, 91.2478, 270);
    private final Pose path2Control1 = poseFactory.of(28.5266, 35.709, 0);

    public static float kV = 1 /6000f, kS = 0.03f, tg = 2900, tgb = -500, tgs = 0;
    public static float kPs=0.001125f, kDs=0.000006f, kIs=0;
    public static float kPb=0.001f, kDb=0, kIb=0;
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
                follow(follower, path1()),
                ShooterON(),
                waitMs(2000),
                parallel(
                        ShooterON(),
                        RezinkiDo(),
                        Zaxvat(),
                        waitMs(7000)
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
        return Paths.line(start, point1).constant(point1);
    }

    public Path path2() {
        return Paths.curve(point1, path2Control1, path2).constant(path2);
    }
}

