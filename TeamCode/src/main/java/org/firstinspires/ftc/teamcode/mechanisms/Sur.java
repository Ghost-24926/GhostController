package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;

public class Sur implements Mechanism {
    private DcMotorEx sur;
    List<HardwareDevice> devices = new ArrayList<>();

    @Override
    public void init(HardwareMap hardwareMap) {
        sur = hardwareMap.get(DcMotorEx.class, "sur");
        sur.setDirection(DcMotorSimple.Direction.REVERSE);

        devices.clear();
        devices.add(sur);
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
        sur.setPower(power);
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
