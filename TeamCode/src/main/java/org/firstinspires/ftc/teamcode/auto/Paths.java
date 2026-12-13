package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class Paths {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55, 7.53, 180);
    private final Pose point1 = poseFactory.of(9.0497, 6.6451, 180);
    private final Pose point2 = poseFactory.of(32.072, 17.4482, -154.862);
    private final Pose point3 = poseFactory.of(9.0044, 108.5296, -75.7879);

    public Pose start() {
        return start;
    }

    public Path path1() {
        return line(start, point1).constant(point1);
    }

    public Path path2() {
        return line(point1, point2).reverseTangent();
    }

    public Path path3() {
        return line(point2, point3).reverseTangent();
    }
}
