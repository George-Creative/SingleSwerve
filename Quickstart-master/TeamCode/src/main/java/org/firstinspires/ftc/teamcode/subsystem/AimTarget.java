package org.firstinspires.ftc.teamcode.subsystem;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.config.PoseConfig;
import org.firstinspires.ftc.teamcode.config.util.TurretConfig;
import org.firstinspires.ftc.teamcode.opmode.util.OpModeStorage;

public class AimTarget extends OpBehavior {
    private TurretConfig config;
    private AimTarget(TurretConfig config){
        this.config = config;
    }
    private static AimTarget m_instance;
    static {
        m_instance = new AimTarget(Config.turretConfig);
        OpObject.RegisterGlobalBehavior(m_instance);
    }
    public static AimTarget getInstance(){return m_instance;}
    private static Follower follower;
    private static Pose targetPose = null;
    private double lastTurretTheta = 0.0;

    public void setTargetPose(Pose targetPose) {
        if (targetPose != null) {
            this.targetPose = targetPose;
        }
    }

    public Pose getTargetPose() {
        return targetPose;
    }

    @Override
    public void Init() {
        follower = Drivetrain.getInstance().getFollower();
        lastTurretTheta = 0.0;
    }

    @Override
    public void Start() {
        follower = Drivetrain.getInstance().getFollower();
        lastTurretTheta = 0.0;
    }
    double x = new PoseConfig().targetPose.x();
    double y = new PoseConfig().targetPose.y();
    @Override
    public void Loop() {
        double currentY = follower.pose().y();
//        targetPose = new Pose(-20, 11);
        switch (OpModeStorage.team){
            case Blue:
                if(targetPose == null){
                    targetPose = new Pose(x, y);
                }
                if(Math.abs(currentY) > 10){
                    targetPose = new Pose(x, y * (currentY / Math.abs(currentY)));
                }
                break;
            case Red:
                if(targetPose == null){
                    targetPose = new Pose(-x, y);
                }
                if(Math.abs(currentY) > 10){
                    targetPose = new Pose(-x, y * (currentY / Math.abs(currentY)));
                }
                break;
        }
    }

    @Override
    public void Stop() {
        targetPose = null;
        follower = null;
        lastTurretTheta = 0.0;
    }

    private static Follower getActiveFollower() {
        if (follower != null) {
            return follower;
        }
        return Drivetrain.getInstance().getFollower();
    }

    private double turretWorldX(Follower f) {
        double h = f.pose().heading();
        return f.pose().x() + config.TURRET_OFFSET_X * Math.cos(h) - config.TURRET_OFFSET_Y * Math.sin(h);
    }

    private double turretWorldY(Follower f) {
        double h = f.pose().heading();
        return f.pose().y() + config.TURRET_OFFSET_X * Math.sin(h) + config.TURRET_OFFSET_Y * Math.cos(h);
    }

    private double dx(){
        Follower f = getActiveFollower();
        if (f == null || targetPose == null) {
            return 0.0;
        }
        return targetPose.x() - turretWorldX(f);
    }
    private double dy(){
        Follower f = getActiveFollower();
        if (f == null || targetPose == null) {
            return 0.0;
        }
        return targetPose.y() - turretWorldY(f);
    }
    public double distance(){
        return Math.hypot(dx(), dy());
    }
    public double turretTheta(){
        Follower f = getActiveFollower();
        if (f == null || targetPose == null) {
            return 0.0;
        }
        double dX = targetPose.x() - turretWorldX(f);
        double dY = targetPose.y() - turretWorldY(f);
        if (Math.hypot(dX, dY) < config.MIN_AIM_DISTANCE) {
            return lastTurretTheta;
        }
        lastTurretTheta = AngleUnit.normalizeRadians(Math.atan2(dY, dX) - f.pose().heading());
        return lastTurretTheta;
    }
}
