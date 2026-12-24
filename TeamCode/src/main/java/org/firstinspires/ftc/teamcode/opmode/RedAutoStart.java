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
        pyrogen.alliance = pyrogen.Alliance.RED;

        AutoPoses paths = new AutoPoses();
        AutoPoses path = new AutoPoses();

        robot = pyrogen.get().init(pyrogen.Mode.AUTO, path.start(), hardwareMap, telemetry);
        Follower follower = robot.drive.follower;

        schedule(new SequentialCommandGroup(
                Commandlet.run(() -> robot.flowerArm.setMode(FlowerArm.Mode.BLOCK)),
                Commandlet.run(() -> robot.shooter.setMode(Shooter.Mode.SPINUP)),
                waitFor(850),
                Commandlet.run(()-> robot.shooter.setMode(Shooter.Mode.SHOOTING)),
                waitFor(3500),
                Commandlet.run(() ->robot.shooter.setMode(Shooter.Mode.IDLE)),
                Commandlet.run(() ->robot.intake.setMode(Intake.Mode.INGEST)),
                Commandlet.run(()->robot.flowerArm.setMode(FlowerArm.Mode.FLOWER)),
                Commandlet.go(follower, path.goRedF1(), 1),
                Commandlet.go(follower, path.getRedF1(), 1),
                Commandlet.go(follower, path.backupRF1(), 1),
                Commandlet.go(follower,path.finalRF1(), 1),
                Commandlet.run(()->robot.shooter.setMode(Shooter.Mode.SPINUP)),
                Commandlet.run(()->robot.flowerArm.setMode(FlowerArm.Mode.BLOCK)),
                Commandlet.run(()->robot.intake.setMode(Intake.Mode.OFF)),
                Commandlet.go(follower, path.shootRedF1(), 1),
                Commandlet.run(()->robot.shooter.setMode(Shooter.Mode.SHOOTING)),
                waitFor(3500) ,
                Commandlet.run(()->robot.shooter.setMode(Shooter.Mode.IDLE)),
                Commandlet.run(()->robot.intake.setMode(Intake.Mode.INGEST)),
                Commandlet.run(()->robot.flowerArm.setMode(FlowerArm.Mode.FLOWER)),
                Commandlet.go(follower,path.goRedF2(), 1),
                Commandlet.go(follower,path.getRedF2(), 1),
                Commandlet.go(follower,path.backupRF2(), 1),
                Commandlet.go(follower,path.finalRF2(), 1),
                Commandlet.run(()->robot.shooter.setMode(Shooter.Mode.SPINUP)),
                Commandlet.go(follower, path.shootRedF2(), 1),
                Commandlet.run(()->robot.flowerArm.setMode(FlowerArm.Mode.BLOCK)),
                Commandlet.run(()->robot.intake.setMode(Intake.Mode.OFF)),
                Commandlet.run(()->robot.shooter.setMode(Shooter.Mode.SHOOTING)),
                waitFor(3500),
                Commandlet.run(()->robot.shooter.setMode(Shooter.Mode.IDLE))

        ));
    }

    @Override
    public void run() {
        robot.hubs.clearCache();
        super.run();
    }
}
