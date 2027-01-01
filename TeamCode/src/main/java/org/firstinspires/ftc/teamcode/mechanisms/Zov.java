package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;

public class Zov implements Mechanism {
    private DcMotorEx zov;
    List<HardwareDevice> devices = new ArrayList<>();

    @Override
    public void init(HardwareMap hardwareMap) {
        zov = hardwareMap.get(DcMotorEx.class, "zov");
        zov.setDirection(DcMotorSimple.Direction.REVERSE);

        devices.clear();
        devices.add(zov);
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
        return zov.getVelocity();
    }

    public void power(double power) {
        zov.setPower(power);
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
