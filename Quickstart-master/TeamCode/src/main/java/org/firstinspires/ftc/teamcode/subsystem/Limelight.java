package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;

public class Limelight extends OpBehavior {
    private Limelight(){}
    private static Limelight instance;
    static {
        instance = new Limelight();
        OpObject.RegisterGlobalBehavior(instance);
    }
    public static Limelight getInstance(){
        return instance;
    }

    private Limelight3A m_limelight;
    private static LLResult result;
    @Override
    public void Init() {
        m_limelight = m_object.hardwareMap.get(Limelight3A.class, "limelight");
        m_limelight.setPollRateHz(100); // This sets how often we ask Limelight for data (100 times per second)
        m_limelight.start(); // This tells Limelight to start looking!

    }

    @Override
    public void Start() {
        m_limelight.start();
    }

    @Override
    public void Loop() {
        m_limelight.pipelineSwitch((OpModeStorage.team == OpModeStorage.Team.Blue) ? 0 : 1); // Switch to pipeline number 0
        result = m_limelight.getLatestResult();
    }

    @Override
    public void Stop() {

    }

    public static double getTx(){
        return result.getTx();
    }
    public static double getTy(){
        return result.getTy();
    }
    public static boolean isVaild(){
        return result.isValid();
    }
}
