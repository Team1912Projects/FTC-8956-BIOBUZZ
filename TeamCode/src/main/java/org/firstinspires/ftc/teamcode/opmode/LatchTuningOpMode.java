package org.firstinspires.ftc.teamcode.opmode;

import static org.firstinspires.ftc.teamcode.RobotConstants.Hardware.LATCH;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

@Config
@TeleOp(name = "Tune: Intake Latch", group = "Tuning")
public class LatchTuningOpMode extends OpMode {
    public static double POSITION = 0.0;

    private ServoEx latch;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        latch = new ServoEx(hardwareMap, LATCH);
    }

    @Override
    public void loop() {
        latch.set(POSITION);
        telemetry.addData("Latch position", POSITION);
        telemetry.update();
    }
}
