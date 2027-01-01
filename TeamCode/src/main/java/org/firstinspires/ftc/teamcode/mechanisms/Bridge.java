package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;

public class Bridge implements Mechanism {
    private DcMotorEx bridge;
    List<HardwareDevice> devices = new ArrayList<>();

    @Override
    public void init(HardwareMap hardwareMap) {
        bridge = hardwareMap.get(DcMotorEx.class, "bridge");
        devices.clear();
        devices.add(bridge);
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

    public double velocity() {
        return bridge.getVelocity();
    }

    public void power(double power) {
        bridge.setPower(power);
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

