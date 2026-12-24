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
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.time.Instant;

@Autonomous
public class SecondTipAuto extends LinearOpMode {

    private Follower follower;
    DcMotor zov, kyskyskys, st;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.6703, 132.9836, 90);
    private final Pose path1 = poseFactory.of(14.2744, 122.3488, 0);
    private final Pose path1Control1 = poseFactory.of(44.233, 109.6971, 0);

    public Command ShooterON(){
        return instant(() ->
                zov.setPower(-1.0));
    }
    public Command ShooterSTOP(){
        return  instant(()->
                zov.setPower(0.0));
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
                        waitMs(10000)
                ),
                ShooterSTOP(),
                Rezinkiposle(),
                NeZaxvat(),
                follow(follower, path1())

        );
    }

    @Override
    public void runOpMode() {
        zov = hardwareMap.get(DcMotor.class,"zov");
        kyskyskys = hardwareMap.get(DcMotor.class,"kyskyskys");
        st = hardwareMap.get(DcMotor.class,"st");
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

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
}

