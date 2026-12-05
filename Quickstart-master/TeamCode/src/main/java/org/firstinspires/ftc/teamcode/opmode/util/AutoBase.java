package org.firstinspires.ftc.teamcode.opmode.util;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateMachine;
import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystem.Drivetrain;

public abstract class AutoBase extends OpObject {
    StateMachine stateMachine;
    StateObject entryState;
    @Override
    public void Init() {
        OpModeStorage.team = setTeam();
        stateMachine = new StateMachine();
        entryState = entryState();
        RegisterBehavior(stateMachine);
    }

    @Override
    public void Start() {
        Drivetrain.getInstance().getFollower().setPose(startPose());
        stateChain(entryState);
        stateMachine.Run(entryState);
    }

    @Override
    public void Loop() {

    }

    @Override
    public void Stop() {
        stateMachine = null;
        entryState = null;
        OpModeStorage.autonomousEndPose = Drivetrain.getInstance().getFollower().pose();
    }

    public abstract OpModeStorage.Team setTeam();
    public abstract Pose startPose();
    public abstract StateObject entryState();
    public abstract StateObject stateChain(StateObject entryState);
}
