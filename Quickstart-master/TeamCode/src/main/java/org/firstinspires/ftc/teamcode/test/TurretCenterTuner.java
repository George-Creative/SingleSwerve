package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Config;

@Configurable
@TeleOp(name = "Turret Center Tuner (Panels)")
public class TurretCenterTuner extends OpMode {
    public static double position = 0.5;
    public Servo turret;
    @Override
    public void init() {
        turret = hardwareMap.get(Servo.class, Config.turret.name);
    }

    @Override
    public void loop() {
        turret.setPosition(position);
    }
}
