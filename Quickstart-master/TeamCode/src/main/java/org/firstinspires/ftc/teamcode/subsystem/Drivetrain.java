package org.firstinspires.ftc.teamcode.subsystem;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.SwerveConfig;

import org.firstinspires.ftc.teamcode.arch.op.OpBehavior;
import org.firstinspires.ftc.teamcode.arch.op.OpObject;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.pedro.MecanumConstants;
import org.firstinspires.ftc.teamcode.pedro.SwerveConstants;

public class Drivetrain extends OpBehavior {
    private Drivetrain(){}
    private static Drivetrain m_instance;
    static {
        m_instance = new Drivetrain();
        OpObject.RegisterGlobalBehavior(m_instance);
    }

    public static Drivetrain getInstance(){
        return m_instance;
    }
    private Follower m_follower;
    public Follower getFollower(){
        return m_follower;
    }
    @Override
    public void Init() {
        switch (Config.driveMode){
            case Swerve:
                m_follower = SwerveConstants.create(m_object.hardwareMap);
                break;
            case Mecanum:
                m_follower = MecanumConstants.create(m_object.hardwareMap);
                break;

        }

        if (m_follower != null) {
            m_follower.update();
        }
    }

    @Override
    public void Start() {
    }

    @Override
    public void Loop() {
        if (m_follower != null && Config.isDrivetrainEnable) {
            m_follower.update();
        }
    }

    @Override
    public void Stop() {
        m_follower = null;
    }
}
