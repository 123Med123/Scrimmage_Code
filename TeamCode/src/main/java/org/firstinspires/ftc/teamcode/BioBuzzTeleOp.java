package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;

/**
 * BIOBUZZ TeleOp: mecanum drive + intake on gamepad1.
 * Drive is robot-centric by default. Press Y to toggle field-centric, and Back to reset the heading.
 *
 * Config names: frontLeft, frontRight, backLeft, backRight, intakeMotor, imu
 */
@TeleOp(name = "BioBuzz TeleOp", group = "BioBuzz")
public class BioBuzzTeleOp extends LinearOpMode {

    // ---- Tunable ----
    private static final double SLOW_FACTOR = 0.4;   // hold left bumper for precision driving
    private static final double INTAKE_POWER = 1.0;

    // Hub orientation for the field-centric IMU. Change to match how the Control Hub is mounted.
    private static final RevHubOrientationOnRobot.LogoFacingDirection LOGO = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection USB = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    @Override
    public void runOpMode() {
        DcMotor fl = hardwareMap.get(DcMotor.class, "frontLeft");
        DcMotor fr = hardwareMap.get(DcMotor.class, "frontRight");
        DcMotor bl = hardwareMap.get(DcMotor.class, "backLeft");
        DcMotor br = hardwareMap.get(DcMotor.class, "backRight");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intakeMotor");
        IMU imu = hardwareMap.get(IMU.class, "imu");

        // Left side reversed. If the robot drives backward or spins wrong, flip these.
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotor m : new DcMotor[]{fl, fr, bl, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO, USB)));

        boolean fieldCentric = false;
        boolean yWas = false;

        telemetry.addLine("Ready. Left stick drive, right stick turn.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Mode toggle and heading reset
            if (gamepad1.y && !yWas) fieldCentric = !fieldCentric;
            yWas = gamepad1.y;
            if (gamepad1.back) imu.resetYaw();

            double y = -gamepad1.left_stick_y;     // forward
            double x = gamepad1.left_stick_x;      // strafe right
            double turn = gamepad1.right_stick_x;  // rotate right

            if (fieldCentric) {
                double heading = imu.getRobotYawPitchRollAngles().getYaw(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.RADIANS);
                double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
                double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);
                x = rotX * 1.1;   // counteract imperfect strafing
                y = rotY;
            }

            double denom = Math.max(1.0, Math.abs(y) + Math.abs(x) + Math.abs(turn));
            double scale = gamepad1.left_bumper ? SLOW_FACTOR : 1.0;
            fl.setPower(scale * (y + x + turn) / denom);
            bl.setPower(scale * (y - x + turn) / denom);
            fr.setPower(scale * (y - x - turn) / denom);
            br.setPower(scale * (y + x - turn) / denom);

            // Intake: right trigger in, left trigger out
            intake.setPower(INTAKE_POWER * (gamepad1.right_trigger - gamepad1.left_trigger));

            telemetry.addData("mode", fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
            telemetry.update();
        }
    }
}
