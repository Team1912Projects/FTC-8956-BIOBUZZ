package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.robot.pyrogen;
import org.firstinspires.ftc.teamcode.utilities.SubsystemLooptimeAverager;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

@Config
public class Camera extends SubsystemBase {


    private final SubsystemLooptimeAverager averager = new SubsystemLooptimeAverager();
    public static final Camera INSTANCE = new Camera();
    private Camera() { }

    private static  AprilTagProcessor aprilTag;
    private final pyrogen robot = pyrogen.get();


    private  VisionPortal visionPortal;

    public Camera(HardwareMap hardwareMap) {
        aprilTag = AprilTagProcessor.easyCreateWithDefaults();
        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam"), aprilTag);
    }

    public double getAverageLoopMs() {
        return averager.getAvgMs();
    }

   @Override
    public void periodic() {
        robot.flightRecorder.addData("april tag", getBearing());
        averager.mark();
        pyrogen robot = pyrogen.get();
        averager.endMark();
    }

    public  double getBearing() {
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {

            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;
                if (singleDet.metadata != null) {
                    return detection.ftcPose.bearing;
                } else {
                    return -999;
                }
            }  else {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                return detection.ftcPose.bearing;
            }
        }
        return -999;
    }



}
