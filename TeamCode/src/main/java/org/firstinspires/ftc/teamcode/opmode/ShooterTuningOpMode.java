package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.robot.Ashwing;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.Shooter;

/** Independent velocity targets for the nectar and pollen shooters. */
@Config
@TeleOp(name = "Tune: Shooter Velocity", group = "Tuning")
public class ShooterTuningOpMode extends OpMode {
    /** Flywheel encoder ticks per second; editable in FTC Dashboard while running. */
    public static double NECTAR_TARGET_VELOCITY = 0.0;
    public static double POLLEN_TARGET_VELOCITY = 0.0;

    private Ashwing robot;

    @Override
    public void init() {
        robot = Ashwing.get().init(Ashwing.Mode.TELEOP, Pose.zero(), hardwareMap,
                new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry()));
        robot.flightRecorder.addLine("<b>Shooter tuning</b>");
        robot.flightRecorder.addLine("Edit NECTAR_TARGET_VELOCITY and POLLEN_TARGET_VELOCITY in FTC Dashboard (ticks/sec).");
        robot.flightRecorder.addLine("Bang-bang cutoff is the configured 50 ticks/sec below each target.");
        robot.flightRecorder.addLine("Hold gamepad 1 A to run the intake; release to stop.");
        robot.flightRecorder.update();
    }

    @Override
    public void loop() {
        double nectarTarget = NECTAR_TARGET_VELOCITY;
        double pollenTarget = POLLEN_TARGET_VELOCITY;
        boolean feeding = gamepad1.a;
        robot.shooter.setVelocity(nectarTarget, pollenTarget);
        robot.intake.setMode(feeding ? Intake.Mode.SLOW_INGEST : Intake.Mode.OFF);
        robot.flightRecorder.addLine("<b>Shooter tuning</b>");
        robot.flightRecorder.addData("Intake (hold A)", gamepad1.a ? "Running" : "Off");
        robot.flightRecorder.addData("Nectar target (ticks/sec)", nectarTarget);
        robot.flightRecorder.addData("Nectar measured (ticks/sec)", Shooter.currentNectarVelocity);
        robot.flightRecorder.addData("Nectar error (ticks/sec)", nectarTarget - Shooter.currentNectarVelocity);
        robot.flightRecorder.addData("Pollen target (ticks/sec)", pollenTarget);
        robot.flightRecorder.addData("Pollen measured (ticks/sec)", Shooter.currentPollenVelocity);
        robot.flightRecorder.addData("Pollen error (ticks/sec)", pollenTarget - Shooter.currentPollenVelocity);
        robot.endLoop();
        robot.shooterLeftServo.set(feeding ? 1.0 : 0.0);
        robot.shooterRightServo.set(feeding ? 1.0 : 0.0);
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.reset();
            robot.shooterLeftServo.set(0.0);
            robot.shooterRightServo.set(0.0);
            robot.drive.follower.stop();
        }
        CommandScheduler.getInstance().reset();
    }
}
