package org.firstinspires.ftc.teamcode.state;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.arch.op.behavior.statemachine.StateObject;
import org.firstinspires.ftc.teamcode.subsystem.Drivetrain;

public class To extends StateObject {
    private Follower follower;
    private Pose pose = null;
    private Pose ctrlP = null;
    public To(Pose pose){
        this.pose = pose;
    }
    public To(Pose pose, Pose ctrlP){
        this.pose = pose;
        this.ctrlP = ctrlP;
    }

    @Override
    public void Init(double timestamp) {
        follower = Drivetrain.getInstance().getFollower();
        Pose currentPose = follower.pose();
        if(ctrlP == null){
            follower.follow(line(currentPose, pose).linear(currentPose.heading(), pose.heading()));
        }else{
            follower.follow(curve(currentPose, ctrlP, pose).linear(currentPose.heading(), pose.heading()));
        }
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
