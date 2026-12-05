package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * BIOBUZZ scoring Auto, Pedro Pathing.
 *
 *   1. Drive from the start spot to the SHOOT point and shoot 4 pollen into the hive.
 *   2. Drive back to the loading zone and intake 4 more.
 *   3. Drive to the SHOOT point again and shoot those 4 (8 in the hive: the tip attempt).
 *   4. Park in the loading zone (LEAVE 3 + PARK 5 are banked even if the shooting fails).
 *
 * If time is running short, the Auto skips ahead and parks. PARK_BY_S is the last moment to start parking.
 *
 * Everything you must check on the real field and robot is in the "TUNE" blocks below.
 * Blue poses are written out; red is the same layout rotated 180 degrees around (72, 72).
 */
@Autonomous(name = "BioBuzz Auto Score", group = "BioBuzz")
public class BioBuzzAutoScore extends OpMode {

    // ---- Alliance ----
    private static final boolean RED = false;

    // ---- Robot ----
    private static final double ROBOT_LENGTH = 17.3;
    private static final double ROBOT_WIDTH  = 18.6;

    // ---- Field and loading zone, BLUE side (inches) ----
    private static final double FIELD      = 144;
    private static final double ZONE_Y_MIN = 24;
    private static final double ZONE_Y_MAX = 48;
    private static final double WALL_GAP   = 4;
    private static final double START_HEADING_DEG = 180;
    private static final boolean START_ABOVE_ZONE = true;

    // ---- TUNE: hive and shooting point (BLUE coordinates, inches) ----
    private static final double HIVE_X = 72;            // centre of the hive on the field. CHECK on the field CAD.
    private static final double HIVE_Y = 72;
    private static final double SHOOT_X = 108;          // where the robot stands to shoot. Pick a spot where shots land.
    private static final double SHOOT_Y = 60;
    private static final boolean SHOOTER_FACES_BACK = false;   // true if the shooter exits the back of the robot

    // ---- TUNE: timing (seconds) ----
    private static final double SPINUP_S   = 1.5;       // wait for flywheels before feeding (also waits for atSpeed)
    private static final double VOLLEY_S   = 3.5;       // time to feed 4 balls
    private static final double INTAKE_S   = 4.0;       // time spent intaking in the loading zone
    private static final double PARK_BY_S  = 24.0;      // start the final park no later than this (auto is 30 s)
    private static final double INTAKE_POWER = 1.0;

    private Follower follower;
    private Shooter shooter;
    private DcMotor intake;

    private PathChain toShoot1, toZone, toShoot2, toPark;
    private Pose startPose, shootPose, zonePose;

    private final ElapsedTime total = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private int state = 0;

    private Pose alliance(double x, double y, double headingRad) {
        if (!RED) return new Pose(x, y, wrap(headingRad));
        return new Pose(FIELD - x, FIELD - y, wrap(headingRad + Math.PI));
    }

    private static double wrap(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad <= -Math.PI) rad += 2 * Math.PI;
        return rad;
    }

    private PathChain line(Pose a, Pose b) {
        return follower.pathBuilder()
                .addPath(new BezierLine(a, b))
                .setLinearHeadingInterpolation(a.getHeading(), b.getHeading())
                .build();
    }

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = hardwareMap.get(DcMotor.class, "intakeMotor");

        double zoneHeading = Math.toRadians(START_HEADING_DEG);
        double startX = FIELD - ROBOT_LENGTH / 2.0;
        double startY = START_ABOVE_ZONE ? ZONE_Y_MAX + ROBOT_WIDTH / 2.0 + 1
                                         : ZONE_Y_MIN - ROBOT_WIDTH / 2.0 - 1;
        double zoneX = FIELD - WALL_GAP - ROBOT_LENGTH / 2.0;
        double zoneY = (ZONE_Y_MIN + ZONE_Y_MAX) / 2.0;

        // Face the hive from the shoot point (blue coordinates), flipped if the shooter fires out the back.
        double aim = Math.atan2(HIVE_Y - SHOOT_Y, HIVE_X - SHOOT_X) + (SHOOTER_FACES_BACK ? Math.PI : 0);

        startPose = alliance(startX, startY, zoneHeading);
        shootPose = alliance(SHOOT_X, SHOOT_Y, aim);
        zonePose  = alliance(zoneX, zoneY, zoneHeading);

        follower.setStartingPose(startPose);
        toShoot1 = line(startPose, shootPose);
        toZone   = line(shootPose, zonePose);
        toShoot2 = line(zonePose, shootPose);
        toPark   = line(shootPose, zonePose);

        telemetry.addData("alliance", RED ? "RED" : "BLUE");
        telemetry.addData("shoot", "%.1f, %.1f, %.0f deg", shootPose.getX(), shootPose.getY(), Math.toDegrees(shootPose.getHeading()));
        telemetry.update();
    }

    @Override
    public void start() {
        total.reset();
        stateTimer.reset();
        state = 0;
    }

    private void go(int next) {
        state = next;
        stateTimer.reset();
    }

    private void startPark(Pose from) {
        shooter.stop();
        intake.setPower(0);
        // Build the park path from wherever the robot is now.
        Pose now = follower.getPose();
        follower.followPath(line(new Pose(now.getX(), now.getY(), now.getHeading()), zonePose), true);
        go(9);
    }

    private void savePose() {
        Pose p = follower.getPose();
        if (p != null) PoseStorage.pose = new Pose(p.getX(), p.getY(), p.getHeading());
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
        if (intake != null) intake.setPower(0);
        if (follower != null) savePose();
    }

    @Override
    public void loop() {
        follower.update();
        savePose();

        // Out of time: abandon whatever is going on and park (LEAVE + PARK = 8 points).
        if (total.seconds() >= PARK_BY_S && state < 9) startPark(null);

        switch (state) {
            case 0: // drive to the shoot point, spinning up on the way
                shooter.setPollen();
                follower.followPath(toShoot1, true);
                go(1);
                break;
            case 1:
                shooter.setPollen();
                if (!follower.isBusy()) go(2);
                break;
            case 2: // volley 1: feed only when the wheels are at speed
                shooter.setPollen();
                if (stateTimer.seconds() > SPINUP_S) shooter.feedWhenReady();
                if (stateTimer.seconds() > SPINUP_S + VOLLEY_S) {
                    shooter.stop();
                    follower.followPath(toZone, true);
                    go(3);
                }
                break;
            case 3: // drive back to the loading zone
                if (!follower.isBusy()) {
                    intake.setPower(INTAKE_POWER);
                    go(4);
                }
                break;
            case 4: // intake 4 more
                if (stateTimer.seconds() > INTAKE_S) {
                    intake.setPower(0);
                    follower.followPath(toShoot2, true);
                    go(5);
                }
                break;
            case 5: // drive to the shoot point
                shooter.setPollen();
                if (!follower.isBusy()) go(6);
                break;
            case 6: // volley 2: this should tip the hive
                shooter.setPollen();
                if (stateTimer.seconds() > SPINUP_S) shooter.feedWhenReady();
                if (stateTimer.seconds() > SPINUP_S + VOLLEY_S) {
                    shooter.stop();
                    follower.followPath(toPark, true);
                    go(9);
                }
                break;
            case 9: // parking (final)
                break;
            default:
                break;
        }

        telemetry.addData("state", state);
        telemetry.addData("time", "%.1f", total.seconds());
        telemetry.addData("x", "%.1f", follower.getPose().getX());
        telemetry.addData("y", "%.1f", follower.getPose().getY());
        telemetry.addData("heading deg", "%.0f", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.addData("shooter v", "%.0f", shooter.velocity());
        telemetry.update();
    }
}
