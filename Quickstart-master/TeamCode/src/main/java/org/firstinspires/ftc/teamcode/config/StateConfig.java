package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.LogicSwitch;
import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.state.To;

public class StateConfig {
    public static StateObject toFlower(Pose ctrl, int Quadrant){
        return new To(ctrl, PoseConfig.flower.get(Quadrant));
    }
    public static StateObject toFlower(int Quadrant){
        return new To(PoseConfig.flower.get(Quadrant));
    }
}
