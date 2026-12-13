package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.RobotConstants;

@TeleOp(name = "Shooter Test", group = "Tuning")
public class ShooterTest extends OpMode {
    private DcMotor shooterNectar;
    private DcMotor shooterPollen;

    private com.qualcomm.robotcore.hardware.CRServo lS;
    private CRServo rS;

    private DcMotor intakeLeft;
    private DcMotor intakeRight;

    @Override
    public void init() {
        shooterNectar = hardwareMap.get(DcMotor.class, RobotConstants.Hardware.SHOOTER_NECTAR);
        shooterPollen = hardwareMap.get(DcMotor.class, RobotConstants.Hardware.SHOOTER_POLLEN);
        intakeLeft = hardwareMap.get(DcMotor.class, "intake1");
        intakeRight = hardwareMap.get(DcMotor.class, "intake2");
        intakeLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeRight.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterNectar.setDirection(RobotConstants.Hardware.SHOOTER_NECTAR_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        shooterPollen.setDirection(RobotConstants.Hardware.SHOOTER_POLLEN_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        shooterNectar.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterPollen.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        lS = hardwareMap.get(com.qualcomm.robotcore.hardware.CRServo.class, "cL");
        rS = hardwareMap.get(com.qualcomm.robotcore.hardware.CRServo.class, "cR");
        rS.setDirection(DcMotorSimple.Direction.REVERSE);

        lS.setPower(RobotConstants.ShooterTuning.TRANSFER_SPEED);
        rS.setPower(RobotConstants.ShooterTuning.TRANSFER_SPEED);


        shooterNectar.setPower(0.0);
        shooterPollen.setPower(0.0);
    }

    @Override
    public void loop() {
        double nectarPower = gamepad1.right_trigger;
        double pollenPower = gamepad1.left_trigger;
        shooterNectar.setPower(nectarPower);
        shooterPollen.setPower(pollenPower);
        if (gamepad1.a) {
            intakeLeft.setPower(1);
            intakeRight.setPower(1);
        } else if (gamepad1.b) {
            intakeLeft.setPower(-1);
            intakeRight.setPower(-1);
        } else {
            intakeLeft.setPower(0);
            intakeRight.setPower(0);
        }
        telemetry.addData("Nectar power", nectarPower);
        telemetry.addData("Pollen power", pollenPower);
        telemetry.update();
    }

    @Override
    public void stop() {
        shooterNectar.setPower(0.0);
        shooterPollen.setPower(0.0);
    }
}
