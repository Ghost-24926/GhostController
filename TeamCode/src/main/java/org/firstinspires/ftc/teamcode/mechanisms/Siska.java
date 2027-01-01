package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;

public class Siska implements Mechanism {
    private DcMotorEx siska;
    List<HardwareDevice> devices = new ArrayList<>();

    @Override
    public void init(HardwareMap hardwareMap) {
        siska = hardwareMap.get(DcMotorEx.class, "siska");

        devices.clear();
        devices.add(siska);
    }

    @Override
    public void initLoop() {
    }

    @Override
    public List<HardwareDevice> getDevices() {
        return devices;
    }

    @Override
    public HardwareDevice getDevice(String name) {
        return null;
    }

    public void power(double power) {
        siska.setPower(power);
    }

    public void stop() {
        power(0);
    }

    public Command run(DoubleSupplier power) {
        return Command.build()
                .setExecute(() -> power(power.getAsDouble()))
                .setEnd(endCondition -> stop())
                .requiring(this);
    }
}
