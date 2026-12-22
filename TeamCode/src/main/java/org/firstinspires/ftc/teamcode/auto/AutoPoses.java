package org.firstinspires.ftc.teamcode.auto;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class AutoPoses {
    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose redrightStart = poseFactory.of(58.5,13.1,90);
    private final Pose redrightHive = poseFactory.of(58.5,13.1,90);
    private final Pose redleftHive = poseFactory.of(58.9,121.1,270);
    private final Pose redF1 = poseFactory.of(12,46.9,180);
    private final Pose redF2 = poseFactory.of(46.5,129.1,90);
    private final Pose blueleftHive = poseFactory.of(84.4,13.1,90);
    private final Pose bluerightHive = poseFactory.of(85.1,121.5,270);
    private final Pose blueF1 = poseFactory.of(128.4,94.6,360);
    private final Pose blueF2 = poseFactory.of(94.6,12.4,270);
    private final Pose redCorner = poseFactory.of(9.4,10.2,270);
    private final Pose backupRedF1 = poseFactory.of(18,46.9,180);
    private final Pose backupRedF2 = poseFactory.of(46.5,124,90);
    private final Pose redPark = poseFactory.of(8.5,109.3,90);
    public Pose start() {
        return redrightStart;
    }

    public Path goRedF1() {
        return line(redrightHive, backupRedF1).constant(backupRedF1);
    }
    public Path getRedF1() {
        return line(backupRedF1,redF1).constant(redF1);
    }
    public Path backupRF1() {
        return line(redF1,backupRedF1).constant(backupRedF1);
    }
    public Path finalRF1() {
        return line(backupRedF1,redF1).constant(redF1);
    }

    public Path shootRedF1() {
        return line(redF1, redleftHive).constant(redleftHive);
    }

    public Path goRedF2() {
        return line(redleftHive, backupRedF2).constant(backupRedF2);
    }
    public Path getRedF2() {
        return line(backupRedF2, redF2).constant(redF2);
    }
    public Path backupRF2() {
        return line(redF2,backupRedF2).constant(backupRedF2);
    }
    public Path finalRF2() {
        return line(backupRedF2,redF2).constant(redF2);
    }

    public Path shootRedF2(){
        return line(redF2, redrightHive).constant(redrightHive);
    }
    public Path redPark(){
        return line(redrightHive,redPark);
    }




}
