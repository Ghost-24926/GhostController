//package org.firstinspires.ftc.teamcode.vision.opModes;
//
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.teamcode.vision.Processor;
//import org.firstinspires.ftc.vision.VisionPortal;
//@Autonomous
//
//public class VisionOpMode extends LinearOpMode {
//    private Processor processor;
//    private VisionPortal visionPortal;
//    @Override
//    public void runOpMode() throws InterruptedException {
//        processor = new Processor(hardwareMap.appContext);
//        visionPortal = VisionPortal.easyCreateWithDefaults(hardwareMap.get(WebcamName.class, "webcum"), processor);
//        waitForStart();
//    }
//}
