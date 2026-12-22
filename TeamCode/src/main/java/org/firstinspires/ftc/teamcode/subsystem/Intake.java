package org.firstinspires.ftc.teamcode.subsystem;

import static org.firstinspires.ftc.teamcode.RobotConstants.IntakeTuning.DISCARD_MOTOR_SPEED;
import static org.firstinspires.ftc.teamcode.RobotConstants.IntakeTuning.INGEST_MOTOR_SPEED;
import static org.firstinspires.ftc.teamcode.RobotConstants.IntakeTuning.SLOW_INGEST_MULTIPLIER;

import com.acmerobotics.dashboard.config.Config;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.robot.pyrogen;
import org.firstinspires.ftc.teamcode.utilities.SubsystemLooptimeAverager;

@Config
public class Intake extends SubsystemBase {
    private final SubsystemLooptimeAverager averager = new SubsystemLooptimeAverager();

    public enum Mode {
        INGEST,
        SLOW_INGEST,
        DISCARD,
        OFF
    }

    public static Mode mode = Mode.OFF;

    private void setMotorPower(double power) {
        pyrogen robot = pyrogen.get();
        robot.intake_motor.set(power);
    }

    public void setMode(Mode mode) {
        Intake.mode = mode;
    }

    public double getAverageLoopMs() {
        return averager.getAvgMs();
    }

    @Override
    public void periodic() {
        averager.mark();
        pyrogen robot = pyrogen.get();

        switch (mode) {
            case INGEST:
                setMotorPower(INGEST_MOTOR_SPEED * robot.getVoltageFeedforwardConstant());
                break;

            case SLOW_INGEST:
                setMotorPower(INGEST_MOTOR_SPEED * SLOW_INGEST_MULTIPLIER * robot.getVoltageFeedforwardConstant());
                break;

            case DISCARD:
                setMotorPower(DISCARD_MOTOR_SPEED * robot.getVoltageFeedforwardConstant());
                break;

            case OFF:
                setMotorPower(0.0);
                break;

            default:
                break;
        }
        averager.endMark();
    }
}
