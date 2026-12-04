package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import java.lang.reflect.Array;
import java.util.ArrayList;
import java.util.Arrays;

public class PoseConfig {
    public static PoseFactory p = PoseFactory.degrees();

    public final static Pose targetPose = p.of(12.25, 20, 0); //第一象限目標位置
    public final static Pose startPose  = p.of(24,  24,  0);
    public final static Pose bluePark   = p.of(60,  -25, 0);
    public final static Pose redPark    = p.of(-60, 25,  180);
    public final static ArrayList<Pose> flower = new ArrayList<>(Arrays.asList(null,
            p.of(70.75, 24.15, 0),      //1
            p.of(-24.15,70.75, 90),     //2
            p.of(-70.75,-24.15,180),    //3
            p.of(24.15, -70.75,270)     //4
    ));



}
