package org.firstinspires.ftc.teamcode.opmode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.auto.Paths;
import org.firstinspires.ftc.teamcode.commands.Commandlet;
import org.firstinspires.ftc.teamcode.robot.pyrogen;

@Autonomous(name = "Three Path Auto", group = "Auto")
public class ThreePathAuto extends CommandOpMode {
    private pyrogen robot;

    @Override
    public void initialize() {
        super.reset();

        Paths paths = new Paths();
        robot = pyrogen.get().init(pyrogen.Mode.AUTO, paths.start(), hardwareMap, telemetry);
        Follower follower = robot.drive.follower;

        schedule(new SequentialCommandGroup(
                Commandlet.shootTeleOp(),
                Commandlet.go(follower, paths.path1(), 1.0),
                Commandlet.go(follower, paths.path2(), 1.0),
                Commandlet.go(follower, paths.path3(), 1.0)
        ));
    }

    @Override
    public void run() {
        robot.hubs.clearCache();
        super.run();
    }
}
