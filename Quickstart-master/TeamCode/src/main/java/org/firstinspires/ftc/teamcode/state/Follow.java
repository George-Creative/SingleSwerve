package org.firstinspires.ftc.teamcode.state;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.subsystem.Drivetrain;

public class Follow extends StateObject {
    private Follower follower;
    private Path path;
    public Follow(Path path){
        this.path = path;
    }

    @Override
    public void Init(double timestamp) {
        follower = Drivetrain.getInstance().getFollower();
        follower.follow(path);
    }

    @Override
    public void Loop(double timestamp, double deltaTime) {
        follower.update();
    }

    @Override
    public boolean IsDone(double timestamp) {
        return !follower.isBusy();
    }
}
