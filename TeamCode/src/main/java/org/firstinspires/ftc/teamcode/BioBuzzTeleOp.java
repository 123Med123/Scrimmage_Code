package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants; // created by the Pedro Quickstart

/**
 * BIOBUZZ TeleOp using Pedro Pathing for driving and positioning.
 *
 * Gamepad 1
 *   Left stick   drive and strafe
 *   Right stick  turn
 *   Left bumper  slow mode
 *   Right trigger / left trigger  intake in / out
 *   Y            toggle robot-centric / field-centric
 *   Back         set the current heading as "forward" for field-centric
 *   A            auto-drive to the loading zone to park (Pedro path)
 *   B            cancel the auto-drive and take back control
 *
 * Drive motor names and odometry come from Pedro's Constants.java. The only config name used here is
 * intakeMotor. The TeleOp starts from the pose the Auto ended at (PoseStorage), or from the start pose below.
 *
 * Blue coordinates; set RED to rotate everything 180 degrees around the field center.
 * Keep the robot and zone numbers in sync with BioBuzzAuto.java.
 */
@TeleOp(name = "BioBuzz TeleOp", group = "BioBuzz")
public class BioBuzzTeleOp extends OpMode {

    private static final boolean RED = false;

    // ---- Same numbers as BioBuzzAuto ----
    private static final double FIELD = 144;
    private static final double ROBOT_LENGTH = 17.3;
    private static final double ROBOT_WIDTH = 18.6;
    private static final double ZONE_Y_MIN = 24, ZONE_Y_MAX = 48;
    private static final double WALL_GAP = 4;

    // Used only when no Auto ran first: where the robot sits at the start of TeleOp.
    private static final Pose DEFAULT_START = new Pose(FIELD - ROBOT_LENGTH / 2.0, ZONE_Y_MAX + ROBOT_WIDTH / 2.0 + 1, Math.toRadians(180));

    // Which way is "forward" for the driver in field-centric mode (degrees in Pedro coordinates, 90 = toward +y).
    // Red is rotated 180 degrees, so the driver faces the other way.
    private static final double DRIVER_FORWARD_DEG = 90;

    private static final double SLOW_FACTOR = 0.4;
    private static final double INTAKE_POWER = 1.0;

    private Follower follower;
    private DcMotor intake;
    private boolean fieldCentric = false;
    private boolean automated = false;
    private boolean yWas, aWas, backWas;
    private double forwardOffsetRad;   // field heading (radians) that the stick's "forward" maps to in field-centric

    private Pose alliance(Pose p) {
        if (!RED) return new Pose(p.getX(), p.getY(), wrap(p.getHeading()));
        return new Pose(FIELD - p.getX(), FIELD - p.getY(), wrap(p.getHeading() + Math.PI));
    }

    /** Wrap an angle to (-pi, pi]. */
    private static double wrap(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad <= -Math.PI) rad += 2 * Math.PI;
        return rad;
    }

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(PoseStorage.pose != null ? PoseStorage.pose : alliance(DEFAULT_START));
        forwardOffsetRad = wrap(Math.toRadians(DRIVER_FORWARD_DEG) + (RED ? Math.PI : 0));
        intake = hardwareMap.get(DcMotor.class, "intakeMotor");
        telemetry.addLine("Ready. A = auto-park, B = cancel, Y = field/robot centric.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
    }

    @Override
    public void loop() {
        // ---- Buttons ----
        if (gamepad1.y && !yWas) fieldCentric = !fieldCentric;
        yWas = gamepad1.y;

        if (gamepad1.back && !backWas) {
            // Make the direction the robot faces right now the driver's "forward". Do not call setPose here:
            // that would corrupt the localizer heading and any path being followed.
            forwardOffsetRad = follower.getHeading();
        }
        backWas = gamepad1.back;

        if (gamepad1.a && !aWas && !automated) {
            Pose now = follower.getPose();
            Pose park = alliance(new Pose(FIELD - WALL_GAP - ROBOT_LENGTH / 2.0, (ZONE_Y_MIN + ZONE_Y_MAX) / 2.0, Math.toRadians(180)));
            follower.followPath(follower.pathBuilder()
                    .addPath(new BezierLine(now, park))
                    .setLinearHeadingInterpolation(now.getHeading(), park.getHeading())
                    .build(), true);
            automated = true;
        }
        aWas = gamepad1.a;

        // ---- Driving ----
        if (automated && (gamepad1.b || !follower.isBusy())) {
            follower.startTeleopDrive();
            automated = false;
        }
        if (!automated) {
            double scale = gamepad1.left_bumper ? SLOW_FACTOR : 1.0;
            follower.setTeleOpDrive(
                    -gamepad1.left_stick_y * scale,
                    -gamepad1.left_stick_x * scale,
                    -gamepad1.right_stick_x * scale,
                    !fieldCentric,    // true = robot-centric
                    forwardOffsetRad);   // used only when field-centric
        }

        // Update after the drive inputs are set so they take effect this loop, not next.
        follower.update();

        // ---- Intake ----
        intake.setPower(INTAKE_POWER * (gamepad1.right_trigger - gamepad1.left_trigger));

        telemetry.addData("mode", automated ? "AUTO-PARK" : (fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC"));
        telemetry.addData("x", "%.1f", follower.getPose().getX());
        telemetry.addData("y", "%.1f", follower.getPose().getY());
        telemetry.addData("heading deg", "%.0f", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.update();
    }
}
