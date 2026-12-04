package org.firstinspires.ftc.teamcode.opmode.auto;


import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.WaitForMillisecond;
import org.firstinspires.ftc.teamcode.config.PathConfig;
import org.firstinspires.ftc.teamcode.opmode.util.AutoBase;
import org.firstinspires.ftc.teamcode.state.Follow;
import org.firstinspires.ftc.teamcode.state.IntakeMode;
import org.firstinspires.ftc.teamcode.subsystem.Intake;

public class ExampleAuto extends AutoBase {

    @Override
    public void setTeam() {
        Red();  // Red() or Blue()
    }

    @Override
    public StateObject entryState() {
        return new Follow(PathConfig.park());
    }

    @Override
    public StateObject stateChain(StateObject entryState) {
        return entryState.Then(new WaitForMillisecond(100), new IntakeMode(Intake.Mode.SHOOT))
                        .Then(new IntakeMode(Intake.Mode.IDLE));
    }
}
