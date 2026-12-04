package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class GoodPaths {

    public final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose start = poseFactory.of(58.9479, 55.9528, 0);
    public final Pose path1 = poseFactory.of(58.4042, 54.4973, 180);
    public final Pose path1Control1 = poseFactory.of(58.7076, 80.9173, 0);
    public final Pose path1Control2 = poseFactory.of(11.4959, 93.7735, 0);
    public final Pose path1Control3 = poseFactory.of(7.566, 27.7427, 0);
    public final Pose path1Control4 = poseFactory.of(52.8723, 26.214, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1Control2, path1Control3, path1Control4, path1).linear(start, path1);
    }
}
