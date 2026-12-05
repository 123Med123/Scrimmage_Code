package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants; // created by the Pedro Quickstart

/**
 * BIOBUZZ Auto, Pedro Pathing: LEAVE (3) + PARK (5) = 8 points.
 *
 * Field: 144 x 144 in, Pedro coordinates (0,0) = bottom-left, x to the right, y up, heading 0 = facing +x.
 * BLUE: loading zone on the right wall, tile row 2, about 24 to 48 in up, 11 in deep.
 * RED : the same layout rotated 180 degrees around the field center.
 *
 * Start: touching the wall (G304), just outside the loading zone, back to the wall, front facing the field.
 * Drive: move off the wall and into the loading zone, then hold.
 *
 * MEASURE and edit the "Robot" and "Loading zone" numbers. Everything else is computed from them.
 */
@Autonomous(name = "BioBuzz Auto", group = "BioBuzz")
public class BioBuzzAuto extends OpMode {

    // ---- Alliance and options ----
    private static final boolean RED = false;
    private static final boolean START_ABOVE_ZONE = true;  // start spot is on the high-y side of the loading zone
    private static final double  START_DELAY_S = 0;        // wait before moving, e.g. to let a partner go first

    // ---- Robot (measure your robot, inches) ----
    // From Sideplates.stl in Blender (units read as mm): width 472 mm incl. wheels, length 440 mm.
    private static final double ROBOT_LENGTH = 17.3;       // front to back (440 mm)
    private static final double ROBOT_WIDTH  = 18.6;       // side to side incl. wheels (472 mm), over the 18 in start cube

    // ---- Field and loading zone, BLUE side (inches) ----
    private static final double FIELD        = 144;
    private static final double ZONE_DEPTH   = 11;         // from the wall into the field
    private static final double ZONE_Y_MIN   = 24;         // zone spans y = 24 to 48 on the right wall
    private static final double ZONE_Y_MAX   = 48;
    private static final double WALL_GAP     = 4;          // park with the back edge this far off the wall (LEAVE needs a gap)
    private static final double START_HEADING_DEG = 180;   // 180 = back to the right wall, front facing the field

    private Follower follower;
    private PathChain park;
    private final ElapsedTime timer = new ElapsedTime();
    private int state = 0;

    /** Blue poses are used as written; for red they are rotated 180 degrees around (72, 72). */
    private Pose alliance(double x, double y, double headingRad) {
        if (!RED) return new Pose(x, y, wrap(headingRad));
        return new Pose(FIELD - x, FIELD - y, wrap(headingRad + Math.PI));
    }

    /** Wrap an angle to (-pi, pi] so red (180 + 180 = 360) does not end up as an unnormalized heading. */
    private static double wrap(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad <= -Math.PI) rad += 2 * Math.PI;
        return rad;
    }

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);

        double heading = Math.toRadians(START_HEADING_DEG);
        double startX = FIELD - ROBOT_LENGTH / 2.0;                         // back edge touching the wall
        double startY = START_ABOVE_ZONE ? ZONE_Y_MAX + ROBOT_WIDTH / 2.0 + 1
                                         : ZONE_Y_MIN - ROBOT_WIDTH / 2.0 - 1;
        double parkX  = FIELD - WALL_GAP - ROBOT_LENGTH / 2.0;              // back edge WALL_GAP off the wall, inside the zone depth
        double parkY  = (ZONE_Y_MIN + ZONE_Y_MAX) / 2.0;                    // middle of the loading zone

        Pose start = alliance(startX, startY, heading);
        Pose parkPose = alliance(parkX, parkY, heading);

        follower.setStartingPose(start);
        park = follower.pathBuilder()
                .addPath(new BezierLine(start, parkPose))
                .setConstantHeadingInterpolation(start.getHeading())
                .build();

        telemetry.addData("alliance", RED ? "RED" : "BLUE");
        telemetry.addData("start", "%.1f, %.1f", start.getX(), start.getY());
        telemetry.addData("park", "%.1f, %.1f", parkPose.getX(), parkPose.getY());
        telemetry.update();
    }

    @Override
    public void start() {
        timer.reset();
        state = 0;
    }

    private void savePose() {
        Pose p = follower.getPose();
        if (p != null) PoseStorage.pose = new Pose(p.getX(), p.getY(), p.getHeading());   // copy, not the live object
    }

    @Override
    public void stop() {
        if (follower != null) savePose();   // final pose, even if the OpMode is stopped early
    }

    @Override
    public void loop() {
        follower.update();
        savePose();   // lets TeleOp start where the Auto ended

        switch (state) {
            case 0: // optional delay, then go
                if (timer.seconds() >= START_DELAY_S) {
                    follower.followPath(park, true);   // true = hold the end point
                    state = 1;
                }
                break;
            case 1: // driving
                if (!follower.isBusy()) state = 2;
                break;
            default: // parked
                break;
        }

        telemetry.addData("state", state);
        telemetry.addData("x", "%.1f", follower.getPose().getX());
        telemetry.addData("y", "%.1f", follower.getPose().getY());
        telemetry.addData("heading deg", "%.0f", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.update();
    }
}
