package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Edit robot hardware, mechanism tuning, aiming, and Pedro configuration here.
 * PID/feedforward values remain zero until calibrated. Modes, targets and telemetry stay in subsystems.
 * Mechanism tuning groups are exposed in FTC Dashboard. Reinitialize after hardware or Pedro config edits.
 */
public final class RobotConstants {
    private RobotConstants() {}

    @Config
    public static class Hardware {
        public static String SHOOTER = "shooter";
        public static String KICKER = "kicker";
        public static String INTAKE = "intake";
        public static String ARM_LEFT = "rampLeft";
        public static String ARM_RIGHT = "rampRight";

        public static boolean SHOOTER_REVERSED = true;
        public static boolean KICKER_REVERSED = false;
        public static boolean INTAKE_REVERSED = false;
        public static boolean ARM_LEFT_REVERSED = false;
        public static boolean ARM_RIGHT_REVERSED = true;
    }

    @Config
    public static class IntakeTuning {
        public static double SLOW_INGEST_MULTIPLIER = 0.4;
        public static double INGEST_MOTOR_SPEED = 1.0;
        public static double DISCARD_MOTOR_SPEED = -1.0;
    }

    @Config
    public static class KickerTuning {
        public static double FEED_MOTOR_SPEED = 1.0;
        public static double BACK_MOTOR_SPEED = -1.0;
    }

    @Config
    public static class FlowerArmTuning {
        public static final double SERVO_RANGE_DEG = 360.0;
        public static final double LEFT_START_DEG  = 180.0; //(135+105)
        public static final double RIGHT_START_DEG =  0.0; //(135-105)
        public static final double STORE_DEG = 0.0;
        public static final double FLOWER_DEG = 110.0;
        public static final double BLOCK_DEG = 70.0;
    }

    @Config
    public static class TeleOpTuning {
        public static double DRIVE_SPEED = 1.0;
        public static double TURN_SPEED = 0.7;
        // Starting values carried from DECODE; tune for this drivetrain.
        public static double HEADING_LOCK_TARGET_DEG = 165.0;
        public static double HEADING_kP = 0.7;
        public static double HEADING_kI = 0.0;
        public static double HEADING_kD = 0.07;
        // Field coordinates, in inches and degrees, used when USE_LAST_POSE is false.
        public static boolean USE_LAST_POSE = true;
        public static double START_X = 0.0;
        public static double START_Y = 0.0;
        public static double START_HEADING_DEG = 0.0;
    }

    @Config
    public static class ShooterTuning {
        // Rows are {distance in feet, flywheel velocity in ticks/second}, in increasing distance order.
        // Placeholder velocities: replace with measured values, then reinitialize to rebuild interpolation.
        public static double[][] DISTANCE_VELOCITY_POINTS = {
                {0, 0}, {1, 0}, {2, 0}, {3, 0},
                {4, 0}, {5, 0}, {6, 0}, {7, 0},
                {8, 0}, {9, 0}, {10, 0}, {11, 0},
                {12, 0}, {13, 0}, {14, 0}, {15, 0}
        };
        public static int VELOCITY_FILTER_SAMPLES = 3;
        public static double MIN_SHOT_DISTANCE_FT = 0.0;
        public static double MAX_SHOT_DISTANCE_FT = 15.0;
        // Enable to apply Dashboard PID/tolerance edits each loop.
        public static boolean tuning = false;
        public static double IDLE_POWER = 0.0; // 0.3;
        public static double TELEOP_VELOCITY_TICKS = 1500.0;
        public static double kV = 0.00042;
        public static double kP = 0.005;
        public static double kI = -0.005;
        public static double kD = -0.00038;
        public static double VELOCITY_TOLERANCE = 0.0;
        // Use full power until the flywheel is this close to target, then let PID finish.
        public static double BANG_BANG_THRESHOLD_TICKS = 80.0;
        public static double SHOT_OFFSET = 0.0;
    }

    @Config
    public static class Aiming {
        public static double TURRET_OFFSET = -.59;
        public static double BLUE_UPPER_HIVE_X = 84.0;
        public static double BLUE_UPPER_HIVE_Y = 88.0;
        public static double FIELD_MIDLINE = 71.5;
    }

    @Config
    public static class Sensors {
        public static double MIN_FEEDFORWARD_VOLTAGE = 9.0;
        public static int BATTERY_FILTER_SAMPLES = 3;
        public static final double IDEAL_VOLTAGE = 12.5;
        public static double TURRET_ENCODER_OFFSET = 241;
    }

    @Config
    public static class TurretTuning {
        // Enable to apply Dashboard PID/tolerance edits each loop.
        public static boolean tuning = false;
        public static double kS = 0;
        public static double kP = 0.0155000067;
        public static double kI = 0.0;
        public static double kD = 0.0003;
        public static double ANGULAR_VELOCITY_FEEDFORWARD = 0.0; // turret output per rad/s of robot rotation
        public static double GEAR_RATIO = 1; // encoder-shaft rotations per turret rotation
        public static double ENCODER_PPR = 4000.0;
        public static double TURRET_ENCODER_CPR = ENCODER_PPR * GEAR_RATIO; // Configure for the new encoder and gearing.
        public static double TURRET_MAX_ANGLE = 170; // deg
        public static double TURRET_PID_TOLERANCE = 0.0; //deg
        public static double TURRET_SAFE_ZONE = 170;
    }

    public static class Pedro {
        // https://shop.swyftrobotics.com/products/swyft-linear-odometry-module
        // Official example: https://cdn.shopify.com/s/files/1/0875/8486/6598/files/swyft_encoder_gobilda_pinpoint_example_code.java?v=1764901678
        public static final double SWYFT_COUNTS_PER_REV = 4096.0;
        public static final double SWYFT_WHEEL_DIAMETER_MM = 38.0;
        public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
            c.frontLeftName.set("frontLeft");
            c.backLeftName.set("backLeft");
            c.frontRightName.set("frontRight");
            c.backRightName.set("backRight");

            c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

            c.manualBrakeMode.set(false);
        });

        // Run the OctoQuad Custom-pod tuner; replace this block with its calibrated output.
        public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
            c.name.set("pinpoint");
            c.xPodOffset.set(-3.0118110236220472);
            c.yPodOffset.set(-6.535433070866143);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
        });

        public static ForesightConfig foresightConfig = new ForesightConfig(
                c -> {
                    Controller primaryTranslationalForward = Controller.proportional(0.8578487635687276);
                    Controller secondaryTranslationalForward = Controller.proportional(0.31695219599751917);
                    Controller primaryTranslationalLateral = Controller.proportional(3.8998092863708047);
                    Controller secondaryTranslationalLateral = Controller.proportional(1.4408753264907128);

                    c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                    c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                    c.coast.set(Controller.proportionalFeedforward(0.02351254238809543));
                    c.brake.set(Controller.proportionalFeedforward(0.019985661029881117));

                    c.headingFeedback.set(Controller.proportional(16.097172981232497));
                    c.headingBrakeCoefficients.set(Vector2D.cartesian(0.030934149835709503, 0.006769229206772925));

                    c.linearBrakeCoefficients.set(Matrix.diag(0.03497176983080196, 0.019992395296432694));
                    c.quadraticBrakeCoefficients.set(Matrix.diag(0.002140917581560157, 0.002255185682361066));

                    c.maxAchievableForwardVelocity.set(64.45037764281078);
                    c.maxAchievableStrafeVelocity.set(50.42337088596487);
                    c.naturalForwardDeceleration.set(83.78884252853261);
                    c.naturalStrafeDeceleration.set(108.30375940124887);
                }
        );

    }
}
