package org.firstinspires.ftc.teamcode.opmode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.LogicSwitch;
import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.WaitForMillisecond;
import org.firstinspires.ftc.teamcode.config.PoseConfig;
import org.firstinspires.ftc.teamcode.config.StateConfig;
import org.firstinspires.ftc.teamcode.opmode.util.AutoBase;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.state.IntakeMode;
import org.firstinspires.ftc.teamcode.subsystem.Intake;

@Autonomous
public class BlueDownFlower extends AutoBase {
    @Override
    public OpModeStorage.Team setTeam() {
        return OpModeStorage.Team.Blue;
    }

    @Override
    public Pose startPose() {
        return PoseConfig.startPose;
    }

    @Override
    public StateObject entryState() {
        return new WaitForMillisecond(300);
    }

    @Override
    public StateObject stateChain(StateObject entryState) {
        return entryState.Then(new WaitForMillisecond(50), new IntakeMode(Intake.Mode.SHOOT))
                .Then(new IntakeMode(Intake.Mode.INTAKE))
                .Then(StateConfig.toFlower(4));
    }
}
