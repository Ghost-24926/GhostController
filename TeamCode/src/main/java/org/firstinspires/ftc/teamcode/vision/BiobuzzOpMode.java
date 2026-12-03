package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
@Autonomous
public class BiobuzzOpMode extends OpMode
{
    BiobuzzPipeline.PollenPipeline pipeline;
    WebcamName web;
    @Override
    public void init() {
        pipeline = new BiobuzzPipeline.PollenPipeline();
        web = hardwareMap.get(WebcamName.class, "webcum");
        OpenCvCamera camera = OpenCvCameraFactory.getInstance().createWebcam(web, 0);
        camera.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener()
        {
            @Override
            public void onOpened()
            {
                // Usually this is where you'll want to start streaming from the camera (see section 4)
                camera.startStreaming(640, 480, OpenCvCameraRotation.UPRIGHT);
                camera.setPipeline(pipeline);
            }
            @Override
            public void onError(int errorCode)
            {
                /*
                 * This will be called if the camera could not be opened
                 */
            }
        });

    }

    @Override
    public void loop() {

    }
}
