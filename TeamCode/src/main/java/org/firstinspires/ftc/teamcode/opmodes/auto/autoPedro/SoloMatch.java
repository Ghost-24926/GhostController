package org.firstinspires.ftc.teamcode.opmodes.auto.autoPedro;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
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
public class SoloMatch extends LinearOpMode {

    private Follower follower;
    DcMotorEx zov, bridge, sur, siska;
    public static float kV = 1 /6000f, kS = 0.03f, tg = 3300, tgb = 400, tgs = -0.6f;
    public static float kPs=0.001125f, kDs=0.000006f, kIs=0;
    public static float kPb=0.001f, kDb=0, kIb=0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(57.9317, 8.1932, -90);
    private final Pose path1 = poseFactory.of(10.5647, 13.6855, -100);
    private final Pose path1Control1 = poseFactory.of(34.308, 18.8751, 0);
    private final Pose point2Start = poseFactory.of(10.5647, 13.6855, -100);
    private final Pose point2 = poseFactory.of(7.6508, 7.2089, -100);
    private final Pose point3Start = poseFactory.of(7.6508, 7.2089, -100);
    private final Pose point3 = poseFactory.of(61.4971, 132.716, 90);
    private final Pose point3Control1 = poseFactory.of(24.7293, 65.1485, 0);
    private final Pose point3Control2 = poseFactory.of(33.4348, 105.0748, 0);
    private final Pose point4Start = poseFactory.of(61.4971, 132.716, 90);
    private final Pose point4 = poseFactory.of(10.868, 120.421, 0);
    private final Pose point4Control1 = poseFactory.of(38.9486, 113.7639, 0);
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
                bridge.setPower(-0.6));
    }
    public Command Rezinkiposle(){
        return  instant(()->
                bridge.setPower(0));
    }
    public Command SiskaON() {
        return instant(() -> {
            siska.setPower(-0.7);
            bridge.setPower(-0.6);
        });
    }
    public Command SiskaOFF() {
        return instant(() -> {
            siska.setPower(0);
            bridge.setPower(0);
        });
    }
    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                ShooterON(),
                waitMs(2000),
                parallel(
                        ShooterON(),
                        RezinkiDo(),
                        Zaxvat(),
                        waitMs(5000)
                ),
                ShooterSTOP(),
                follow(follower, path1()),
                parallel(
                        follow(follower, path2()),
                        SiskaON(),
                        waitMs(1500)),
                follow(follower, path3()),
                ShooterON(),
                waitMs(2000),
                parallel(
                        ShooterON(),
                        RezinkiDo(),
                        Zaxvat(),
                        waitMs(5000)
                ),
                ShooterSTOP(),
                follow(follower, path4())
        );
    }

    @Override
    public void runOpMode() {
        zov = hardwareMap.get(DcMotorEx.class,"zov");
        bridge = hardwareMap.get(DcMotorEx.class,"bridge");
        sur = hardwareMap.get(DcMotorEx.class,"sur");
        siska = hardwareMap.get(DcMotorEx.class, "siska");
        zov.setDirection(DcMotorSimple.Direction.REVERSE);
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
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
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
            zov.setPower(ffcc);
            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3Control2, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }
}
