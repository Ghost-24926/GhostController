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
    DcMotorEx zov, kyskyskys, st;
    public static float kV = 1 /6000f, kS = 0.03f, tg = 4000;
    public static float kP=0.005f, kD=0, kI=0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.6703, 132.9836, 90);
    private final Pose path1 = poseFactory.of(14.2744, 122.3488, 0);
    private final Pose path1Control1 = poseFactory.of(44.233, 109.6971, 0);
    FeedForwardCoefs ff = new FeedForwardCoefs(kV, kS);
    FeedForwardCalculate ffc = new FeedForwardCalculate(ff);
    PIDCoefficents pd = new PIDCoefficents(kP, kI, kD);
    PIDCalculate pdc = new PIDCalculate(pd);

    public Command ShooterON(){
        return instant(() ->{
                ffc.setTarget(tg);
                pdc.updateTarget(tg);
    });
    }
    public Command ShooterSTOP(){
        return instant(() ->{
            ffc.setTarget(0);
            pdc.updateTarget(0);
        });
    }
    public Command Zaxvat(){
        return  instant(() ->
                st.setPower(0.2));
    }
    public Command NeZaxvat(){
        return  instant(()->
                st.setPower(0));
    }
    public  Command RezinkiDo(){
        return instant(()->
                kyskyskys.setPower(-0.6));
    }
    public Command Rezinkiposle(){
        return  instant(()->
                kyskyskys.setPower(0));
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
                Rezinkiposle(),
                NeZaxvat(),
                follow(follower, path1())

        );
    }

    @Override
    public void runOpMode() {
        zov = hardwareMap.get(DcMotorEx.class,"zov");
        kyskyskys = hardwareMap.get(DcMotorEx.class,"kyskyskys");
        st = hardwareMap.get(DcMotorEx.class,"st");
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
            pd.setkD(kD);
            pd.setkP(kP);
            pd.setkI(kI);
            ffc.updateFeedCoefs(ff);
            pdc.updateCoefs(pd);
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            pdc.updateCurrent((float) (zov.getVelocity()*60/28));
            double ffcc = ffc.calculate() + pdc.calculate();
            zov.setPower(ffcc);
            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
}

