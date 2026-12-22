package org.firstinspires.ftc.teamcode.opmode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import static org.firstinspires.ftc.teamcode.commands.Commandlet.waitFor;

import org.firstinspires.ftc.teamcode.auto.AutoPoses;


import org.firstinspires.ftc.teamcode.commands.Commandlet;
import org.firstinspires.ftc.teamcode.robot.pyrogen;
import org.firstinspires.ftc.teamcode.subsystem.FlowerArm;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.subsystem.Shooter;

@Autonomous(name = "AutoTest", group = "Auto")
public class RedAutoStart extends CommandOpMode {
    private pyrogen robot;


    @Override
    public void initialize() {
        super.reset();

        AutoPoses paths = new AutoPoses();
        AutoPoses path = new AutoPoses();

        robot = pyrogen.get().init(pyrogen.Mode.AUTO, path.start(), hardwareMap, telemetry);
        Follower follower = robot.drive.follower;

        schedule(new SequentialCommandGroup(
                Commandlet.run(() -> robot.shooter.setMode(Shooter.Mode.SPINUP)),
                waitFor(850),
                Commandlet.run(() -> robot.shooter.setMode(Shooter.Mode.SHOOTING)),
                waitFor(1500),
                Commandlet.run(() -> robot.shooter.setMode(Shooter.Mode.IDLE)),
                Commandlet.run(() -> robot.flowerArm.setMode(FlowerArm.Mode.FLOWER)),
                Commandlet.intakeSet(Intake.Mode.INGEST),

                Commandlet.go(follower, path.goRedF1(), 1.0),
                Commandlet.go(follower, path.getRedF1(), 1.0),
                Commandlet.go(follower, path.backupRF1(), 1.0),
                Commandlet.go(follower, path.finalRF1(), 1.0),


                Commandlet.go(follower, path.shootRedF1(), 1.0),
                Commandlet.intakeSet(Intake.Mode.OFF),

                Commandlet.run(() -> robot.shooter.setMode(Shooter.Mode.SPINUP)),
                waitFor(850),
                Commandlet.run(() -> robot.shooter.setMode(Shooter.Mode.SHOOTING))


                //Commandlet.go(follower, paths.path3(), 1.0)
        ));
    }

    @Override
    public void run() {
        robot.hubs.clearCache();
        super.run();
    }
}
