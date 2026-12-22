package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.RobotConstants.Sensors.*;
import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.*;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.device.AbsoluteAnalogEncoder;
import org.firstinspires.ftc.teamcode.subsystem.Hubs;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.FlowerArm;
import org.firstinspires.ftc.teamcode.subsystem.Camera;
import org.firstinspires.ftc.teamcode.subsystem.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystem.Shooter;
import org.firstinspires.ftc.teamcode.subsystem.Turret;
import org.firstinspires.ftc.teamcode.utilities.BasicFilter;
import org.firstinspires.ftc.teamcode.utilities.RunningAverageFilter;


import java.util.List;

@Config
public class pyrogen {
    private static final pyrogen inst = new pyrogen();

    public enum Mode {
        AUTO,
        TELEOP
    }

    public enum Alliance {
        RED, BLUE
    }

    // alliance settings
    public static Alliance alliance = Alliance.BLUE;
    public static Mode mode = Mode.AUTO;

    // hardware (besides dt, managed by pedro)
    public MotorEx shooter_motor;
    public MotorEx kicker_motor;
    public MotorEx intake_motor;
    public ServoEx leftServo;
    public ServoEx rightServo;
    public CRServo turretLeft, turretRight;

    // sensors
    public VoltageSensor batterySensor;
    private final BasicFilter batteryFilter = new RunningAverageFilter(BATTERY_FILTER_SAMPLES);

    // hubs
    public List<LynxModule> lynxModules;
    public HardwareMap hardwareMap;

    // Subsystems registered with the SolversLib scheduler
    public Hubs hubs;
    public MecanumDrive drive;
    public Shooter shooter;
    public Intake intake;
    public FlowerArm flowerArm;
    public Camera camera;
    public Turret turret;

    // for writing logs
    public MultipleTelemetry flightRecorder;
    public AbsoluteAnalogEncoder turretEncoder;
    public DcMotorEx turretQuadratureEncoder;
    private boolean turretTuningOnly;

    // for feedforward
    private double lastMeasuredVoltage = IDEAL_VOLTAGE;

    public static pyrogen get() {
        return inst;
    }

    private pyrogen() {}

    public void reset() {
        Turret.targetPower = 0.0;
        turret.setMode(Turret.Mode.RAW);
        Turret.mode = Turret.Mode.RAW;
        Turret.lastMode = Turret.Mode.RAW;
        turretLeft.set(0.0);
        turretRight.set(0.0);
        if (!turretTuningOnly) {
            intake.setMode(Intake.Mode.OFF);
            flowerArm.setMode(FlowerArm.Mode.STORE);
            shooter.setPower(0.0);
        }
    }


    public pyrogen init(Mode mode, Pose pose, HardwareMap map, Telemetry t) {
        CommandScheduler.getInstance().reset();
        batteryFilter.reset();

        pyrogen.mode = mode;
        hardwareMap = map;
        lynxModules = map.getAll(LynxModule.class);
        lynxModules.forEach(x -> {
            x.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        });

        t.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        flightRecorder = new MultipleTelemetry(t);
        hubs = new Hubs();

        lastMeasuredVoltage = IDEAL_VOLTAGE;

        batterySensor = map.getAll(VoltageSensor.class).iterator().next();
        lastMeasuredVoltage = batterySensor.getVoltage();
        batteryFilter.updateValue(IDEAL_VOLTAGE / Math.max(lastMeasuredVoltage, MIN_FEEDFORWARD_VOLTAGE));

        shooter_motor = new MotorEx(map, SHOOTER);
        shooter_motor.setInverted(SHOOTER_REVERSED);
        shooter_motor.setRunMode(Motor.RunMode.RawPower);

        kicker_motor = new MotorEx(map, KICKER);
        kicker_motor.setInverted(KICKER_REVERSED);
        kicker_motor.setRunMode(Motor.RunMode.RawPower);

        intake_motor = new MotorEx(map, INTAKE);
        intake_motor.setInverted(INTAKE_REVERSED);
        intake_motor.setRunMode(Motor.RunMode.RawPower);

        leftServo = new ServoEx(map, ARM_LEFT);
        rightServo = new ServoEx(map, ARM_RIGHT);
        leftServo.setInverted(ARM_LEFT_REVERSED);
        rightServo.setInverted(ARM_LEFT_REVERSED);

        drive = new MecanumDrive(map, pose);
        shooter = new Shooter();
        intake = new Intake();
        flowerArm = new FlowerArm();

        camera = new Camera(map);

        // SolversLib runs subsystem periodic methods in registration order.
        // Register the turret after the drive so tracking uses this loop's pose.
        reset();
        return inst;
    }

    public double getVoltage() {
        return lastMeasuredVoltage;
    }

    public double getVoltageFeedforwardConstant() {
        return batteryFilter.getFilteredOutput();
    }

    public void endLoop() {
        // Clear before any scheduler subsystem reads; subsystem iteration order is unspecified.
        hubs.clearCache();
        flightRecorder.addData("Alliance", alliance.toString());
        lastMeasuredVoltage = batterySensor.getVoltage();
        flightRecorder.addData("Battery (V)", lastMeasuredVoltage);
        double safeVoltage = Math.max(lastMeasuredVoltage, MIN_FEEDFORWARD_VOLTAGE);
        batteryFilter.updateValue(IDEAL_VOLTAGE / safeVoltage);

        CommandScheduler.getInstance().run();
        flightRecorder.addLine("<b>Loop timing</b>");
        double loopSeconds = hubs.getDeltaTime();
        if (loopSeconds > 0) {
            flightRecorder.addData("Loop rate (Hz)", 1.0 / loopSeconds);
        }

        flightRecorder.addData("Drivetrain average (ms)", drive.getAverageLoopMs());
        flightRecorder.addData("Shooter average (ms)", shooter.getAverageLoopMs());
        flightRecorder.addData("Intake average (ms)", intake.getAverageLoopMs());
        flightRecorder.addData("FlowerArm average (ms)", flowerArm.getAverageLoopMs());
        flightRecorder.update();
    }
}
