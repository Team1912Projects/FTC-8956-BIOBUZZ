package org.firstinspires.ftc.teamcode.subsystem;

import static org.firstinspires.ftc.teamcode.RobotConstants.ShooterTuning.*;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.robot.Ashwing;
import org.firstinspires.ftc.teamcode.utilities.RunningAverageFilter;
import org.firstinspires.ftc.teamcode.utilities.SubsystemLooptimeAverager;

@Config
public class Shooter extends SubsystemBase {
    public enum Mode {
        RAW,
        FIXED,
        DYNAMIC
    }

    public static Mode mode = Mode.RAW;
    public static double targetNectarVelocityTicks = 0.0;
    public static double targetPollenVelocityTicks = 0.0;
    public static double targetNectarRawPower = 0.0;
    public static double targetPollenRawPower = 0.0;
    public static double currentNectarVelocity = 0.0;
    public static double currentPollenVelocity = 0.0;

    private final RunningAverageFilter nectarVelocityFilter = new RunningAverageFilter(VELOCITY_FILTER_SAMPLES);
    private final RunningAverageFilter pollenVelocityFilter = new RunningAverageFilter(VELOCITY_FILTER_SAMPLES);
    private final Ashwing robot = Ashwing.get();
    private final SubsystemLooptimeAverager averager = new SubsystemLooptimeAverager();
    public double getAverageLoopMs() {
        return averager.getAvgMs();
    }

    @Override
    public void periodic() {
        averager.mark();

        nectarVelocityFilter.updateValue(robot.shooterNectar.getCorrectedVelocity());
        pollenVelocityFilter.updateValue(robot.shooterPollen.getCorrectedVelocity());
        currentNectarVelocity = nectarVelocityFilter.getFilteredOutput();
        currentPollenVelocity = pollenVelocityFilter.getFilteredOutput();

        robot.flightRecorder.addLine("<b>Shooter</b>");
        robot.flightRecorder.addData("Shooter mode", mode);
        switch (mode) {
            case RAW:
                rawMode();
                break;
            case FIXED:
                velocityMode();
                break;
            case DYNAMIC:
                dynamicMode();
                break;
            default:
                break;
        }

        averager.endMark();
    }

    public void setMode(Mode mode) {
        Shooter.mode = mode;
    }

    public Mode getMode() { return mode; }

    private double nectarVelocityRegression(double distanceFt) {
        return 0.0;
    }

    private double pollenVelocityRegression(double distanceFt) {
        return 0.0;
    }

    public void setVelocity(double nectarVelocity, double pollenVelocity) {
        mode = Mode.FIXED;
        targetNectarVelocityTicks = nectarVelocity;
        targetPollenVelocityTicks = pollenVelocity;
    }

    public void setVelocity(double velocity) {
        setVelocity(velocity, velocity);
    }

    public void setPower(double nectarPower, double pollenPower) {
        mode = Mode.RAW;
        targetNectarRawPower = nectarPower;
        targetPollenRawPower = pollenPower;
    }

    public void setPower(double power) {
        setPower(power, power);
    }

    public void setIdle() {
        setPower(IDLE_POWER);
    }

    private void velocityMode() {
        double nectarOutput = calculateVelocityOutput(currentNectarVelocity, targetNectarVelocityTicks);
        double pollenOutput = calculateVelocityOutput(currentPollenVelocity, targetPollenVelocityTicks);

        robot.shooterNectar.set(nectarOutput);
        robot.shooterPollen.set(pollenOutput);
        logData();
    }

    private void dynamicMode() {
        double distanceToGoal = Range.clip(robot.drive.getAimTarget().distance, MIN_SHOT_DISTANCE_FT, MAX_SHOT_DISTANCE_FT);
        targetNectarVelocityTicks = nectarVelocityRegression(distanceToGoal) + SHOT_OFFSET;
        targetPollenVelocityTicks = pollenVelocityRegression(distanceToGoal) + SHOT_OFFSET;

        robot.shooterLeftServo.set(1.0);
        robot.shooterRightServo.set(1.0);

        robot.shooterNectar.set(calculateVelocityOutput(currentNectarVelocity, targetNectarVelocityTicks));
        robot.shooterPollen.set(calculateVelocityOutput(currentPollenVelocity, targetPollenVelocityTicks));
        robot.flightRecorder.addData("Target distance (ft)", distanceToGoal);
        logData();
    }

    private double calculateVelocityOutput(double currentVelocity, double targetVelocity) {
        return targetVelocity - currentVelocity > BANG_BANG_THRESHOLD_TICKS ? 1.0 : 0.0;
    }

    private void rawMode() {
        robot.shooterNectar.set(targetNectarRawPower);
        robot.shooterPollen.set(targetPollenRawPower);
    }

    private void logData() {
        double distanceToGoal = Range.clip(robot.drive.getAimTarget().distance, MIN_SHOT_DISTANCE_FT, MAX_SHOT_DISTANCE_FT);
        robot.flightRecorder.addData("Target distance (ft)", distanceToGoal);
        robot.flightRecorder.addData("Nectar target (ticks/s)", targetNectarVelocityTicks);
        robot.flightRecorder.addData("Nectar velocity (ticks/s)", currentNectarVelocity);
        robot.flightRecorder.addData("Pollen target (ticks/s)", targetPollenVelocityTicks);
        robot.flightRecorder.addData("Pollen velocity (ticks/s)", currentPollenVelocity);
    }

    public boolean isAtTargetVelocity() {
        return mode != Mode.RAW
                && currentNectarVelocity >= targetNectarVelocityTicks - BANG_BANG_THRESHOLD_TICKS
                && currentPollenVelocity >= targetPollenVelocityTicks - BANG_BANG_THRESHOLD_TICKS;
    }
}
