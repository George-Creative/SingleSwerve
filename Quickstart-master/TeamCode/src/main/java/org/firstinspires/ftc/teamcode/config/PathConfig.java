package org.firstinspires.ftc.teamcode.config;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.paths.Path;

public class PathConfig {
    public static Path park() {
        return line(PoseConfig.startPose, PoseConfig.bluePark).linear(PoseConfig.startPose, PoseConfig.bluePark);
    }
}
