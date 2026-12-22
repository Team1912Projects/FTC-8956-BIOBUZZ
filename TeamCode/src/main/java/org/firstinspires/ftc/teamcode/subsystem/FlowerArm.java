package org.firstinspires.ftc.teamcode.subsystem;

import static org.firstinspires.ftc.teamcode.RobotConstants.FlowerArmTuning;

import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.robot.pyrogen;
import org.firstinspires.ftc.teamcode.utilities.SubsystemLooptimeAverager;

public class FlowerArm extends SubsystemBase {
    private final SubsystemLooptimeAverager averager = new SubsystemLooptimeAverager();

    public enum Mode {
        FLOWER,
        BLOCK,
        STORE
    }

    public static Mode mode = Mode.STORE;

    public void setMode(Mode mode) {
        FlowerArm.mode = mode;
    }

    public double getAverageLoopMs() {
        return averager.getAvgMs();
    }

    private static double angleToServo(double angleDeg) {
        return angleDeg / FlowerArmTuning.SERVO_RANGE_DEG;
    }

    public double[] getPosition(Mode mode) {
        double[] pos = {FlowerArmTuning.RIGHT_START_DEG,FlowerArmTuning.LEFT_START_DEG};
        if (mode == Mode.FLOWER) {
            pos[0] = angleToServo(FlowerArmTuning.RIGHT_START_DEG + FlowerArmTuning.FLOWER_DEG);
            pos[1] = angleToServo(FlowerArmTuning.LEFT_START_DEG - FlowerArmTuning.FLOWER_DEG);
            return pos;
        }
        if (mode == Mode.BLOCK) {
            pos[0] = angleToServo(FlowerArmTuning.RIGHT_START_DEG + FlowerArmTuning.BLOCK_DEG);
            pos[1] = angleToServo(FlowerArmTuning.LEFT_START_DEG - FlowerArmTuning.BLOCK_DEG);
            return pos;
        }
        return pos;
    }

    @Override
    public void periodic() {
        averager.mark();
        double[] position = getPosition(mode);
        pyrogen robot = pyrogen.get();
        robot.leftServo.set(position[1]);
        robot.rightServo.set(position[0]);
        robot.flightRecorder.addLine("<b>FlowerArm</b>");
        robot.flightRecorder.addData("FlowerArm mode", mode);
        robot.flightRecorder.addData("FlowerArm commanded position", position);
        averager.endMark();
    }
}
