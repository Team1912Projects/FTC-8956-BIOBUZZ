package org.firstinspires.ftc.teamcode.cmd;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.robot.Ashwing;

public class SetShooter extends CommandBase {
    private final Ashwing robot = Ashwing.get();
    private final double nectarTargetVelocity;
    private final double pollenTargetVelocity;

    public SetShooter(double targetVelocity) {
        this(targetVelocity, targetVelocity);
    }

    public SetShooter(double nectarTargetVelocity, double pollenTargetVelocity) {
        this.nectarTargetVelocity = nectarTargetVelocity;
        this.pollenTargetVelocity = pollenTargetVelocity;
        addRequirements(robot.shooter);
    }

    @Override
    public void initialize() {
        robot.shooter.setVelocity(nectarTargetVelocity, pollenTargetVelocity);
    }

    @Override
    public boolean isFinished() {
        return robot.shooter.isAtTargetVelocity();
    }
}
