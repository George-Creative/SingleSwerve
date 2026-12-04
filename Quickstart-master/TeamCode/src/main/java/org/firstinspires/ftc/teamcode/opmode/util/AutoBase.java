package org.firstinspires.ftc.teamcode.opmode.util;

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
        stateMachine = new StateMachine();
        entryState = entryState();
        RegisterBehavior(stateMachine);
    }

    @Override
    public void Start() {
        stateMachine.Run(stateChain(entryState));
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
    public abstract void setTeam();
    protected void Red(){
        OpModeStorage.team = OpModeStorage.Team.Red;
    }
    protected void Blue(){
        OpModeStorage.team = OpModeStorage.Team.Blue;
    }
    public abstract StateObject entryState();
    public abstract StateObject stateChain(StateObject entryState);
}
