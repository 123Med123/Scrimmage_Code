package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants; // from the Pedro Quickstart
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * BioBuzz Auto (Pedro Pathing, mecanum, 3-wheel odometry, optional Limelight 3A).
 *
 * Two modes, picked by USE_SHOOTER:
 *   false: LEAVE + PARK only (3 + 5 = 8 pts). Works with no shooter fitted. Use this until the shooter is built.
 *   true : drive to the shooting spot, aim, launch SHOTS elements into the hive up-cell (tip = 20 pts), then park.
 *
 * Field: 144 x 144 in, (0,0) bottom-left, heading in radians (0 = facing +x).
 * All poses below are for the BLUE side. Set RED = true to mirror them across x = 72.
 * The numbers are PLACEHOLDERS: measure your start spot, loading zone and shooting spot, then edit them.
 */
@Autonomous(name = "BioBuzz Auto", group = "BioBuzz")
public class BioBuzzAutoTipHive extends OpMode {

    // ---- Switches ----
    private static final boolean RED = false;               // mirror the whole auto for the red side
    private static final boolean USE_SHOOTER = false;       // false = leave + park only
    private static final boolean USE_LIMELIGHT_ALIGN = false; // fine aim using a Limelight pipeline that sees a hive target

    // ---- Poses (BLUE side, EDIT THESE) ----
    private static final Pose START = new Pose(9, 40, Math.toRadians(0));   // touching the wall, 4 pollen loaded
    private static final Pose SHOOT = new Pose(40, 56, Double.NaN);          // heading is computed to face the hive
    private static final Pose PARK  = new Pose(14, 20, Math.toRadians(0));   // partly inside the loading zone
    private static final double HIVE_X = 72, HIVE_Y = 72;

    // ---- Shooting ----
    private static final int    SHOTS         = 4;
    private static final double SPINUP_MAX_S  = 3.0;
    private static final double FEED_PULSE_S  = 0.35;
    private static final double FEED_GAP_S    = 0.45;
    private static final double PARK_BY_S     = 26.0;   // abandon shooting after this so we still park (auto is 30 s)

    // ---- Limelight aim (P control on tx, degrees) ----
    private static final int    LL_PIPELINE   = 0;
    private static final double AIM_KP        = 0.02;   // turn power per degree of error
    private static final double AIM_TOL_DEG   = 1.0;
    private static final double AIM_MAX_S     = 1.5;

    private Follower follower;
    private Shooter shooter;
    private Limelight3A limelight;
    private PathChain pathToShoot, pathToPark, pathDirectPark;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime autoTimer = new ElapsedTime();
    private int state = 0;
    private int shotsFired = 0;
    private boolean feeding = false;

    private static final int S_TO_SHOOT = 0, S_AIM = 1, S_SPINUP = 2, S_FIRE = 3, S_TO_PARK = 4, S_DONE = 5;

    private Pose side(Pose p) {
        if (!RED) return p;
        return new Pose(144 - p.getX(), p.getY(), Double.isNaN(p.getHeading()) ? Double.NaN : Math.PI - p.getHeading());
    }

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);

        Pose start = side(START);
        Pose park = side(PARK);
        double hx = RED ? 144 - HIVE_X : HIVE_X;
        double aim = Math.atan2(HIVE_Y - SHOOT.getY(), hx - side(SHOOT).getX());
        Pose shoot = new Pose(side(SHOOT).getX(), SHOOT.getY(), aim);

        follower.setStartingPose(start);

        pathDirectPark = follower.pathBuilder()
                .addPath(new BezierLine(start, park))
                .setLinearHeadingInterpolation(start.getHeading(), park.getHeading())
                .build();
        pathToShoot = follower.pathBuilder()
                .addPath(new BezierLine(start, shoot))
                .setLinearHeadingInterpolation(start.getHeading(), aim)
                .build();
        pathToPark = follower.pathBuilder()
                .addPath(new BezierLine(shoot, park))
                .setLinearHeadingInterpolation(aim, park.getHeading())
                .build();

        if (USE_SHOOTER) shooter = new Shooter(hardwareMap);
        if (USE_LIMELIGHT_ALIGN) {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(LL_PIPELINE);
        }
        telemetry.addLine("Ready. Side: " + (RED ? "RED" : "BLUE") + ", shooter: " + USE_SHOOTER);
        telemetry.update();
    }

    @Override
    public void start() {
        autoTimer.reset();
        if (limelight != null) limelight.start();
        if (USE_SHOOTER) {
            shooter.setPollen();                 // spin up while driving
            follower.followPath(pathToShoot, true);
            setState(S_TO_SHOOT);
        } else {
            follower.followPath(pathDirectPark, true);
            setState(S_TO_PARK);
        }
    }

    @Override
    public void loop() {
        follower.update();
        step();
        telemetry.addData("state", state);
        telemetry.addData("shots", shotsFired);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading deg", Math.toDegrees(follower.getPose().getHeading()));
        if (USE_SHOOTER) telemetry.addData("flywheel", shooter.velocity());
        telemetry.update();
    }

    private void step() {
        // Time is running out: stop shooting and park.
        if (USE_SHOOTER && state < S_TO_PARK && autoTimer.seconds() > PARK_BY_S) {
            goPark();
            return;
        }
        switch (state) {
            case S_TO_SHOOT:
                if (!follower.isBusy()) {
                    if (USE_LIMELIGHT_ALIGN) { follower.startTeleopDrive(); setState(S_AIM); }
                    else setState(S_SPINUP);
                }
                break;

            case S_AIM: {
                LLResult r = limelight.getLatestResult();
                boolean seen = r != null && r.isValid();
                double tx = seen ? r.getTx() : 0;
                if (!seen || Math.abs(tx) <= AIM_TOL_DEG || stateTimer.seconds() > AIM_MAX_S) {
                    follower.setTeleOpDrive(0, 0, 0, true);
                    follower.holdPoint(follower.getPose());
                    setState(S_SPINUP);
                } else {
                    // Target right of center (tx > 0) means turn clockwise, which is negative in Pedro.
                    follower.setTeleOpDrive(0, 0, -AIM_KP * tx, true);
                }
                break;
            }

            case S_SPINUP:
                if (shooter.atSpeed() || stateTimer.seconds() > SPINUP_MAX_S) setState(S_FIRE);
                break;

            case S_FIRE:
                if (shotsFired >= SHOTS) { goPark(); break; }
                if (!feeding && stateTimer.seconds() > FEED_GAP_S
                        && (shooter.atSpeed() || stateTimer.seconds() > FEED_GAP_S + 1.0)) {
                    shooter.feed(Shooter.FEED_POWER); feeding = true; stateTimer.reset();
                } else if (feeding && stateTimer.seconds() > FEED_PULSE_S) {
                    shooter.feed(0); feeding = false; shotsFired++; stateTimer.reset();
                }
                break;

            case S_TO_PARK:
                if (!follower.isBusy()) setState(S_DONE);
                break;

            default:
                break;
        }
    }

    private void goPark() {
        shooter.stop();
        follower.followPath(pathToPark, true);
        setState(S_TO_PARK);
    }

    private void setState(int s) { state = s; stateTimer.reset(); }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
        if (limelight != null) limelight.stop();
    }
}
