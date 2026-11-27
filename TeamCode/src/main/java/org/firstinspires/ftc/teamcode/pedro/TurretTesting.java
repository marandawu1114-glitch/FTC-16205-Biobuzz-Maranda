package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.pedro.mechanisms.ServoTurret;

@TeleOp(name = "TurretTesting", group = "Testing")
public class TurretTesting extends LinearOpMode {

    private ServoTurret turret;
    private Follower follower;

    private boolean autoTrackMode = false;
    private boolean testNinetyDeg = false;

    @Override
    public void runOpMode() {
        Gamepad currentGamepad1 = new Gamepad();
        Gamepad previousGamepad1 = new Gamepad();

        turret = new ServoTurret();
        turret.init(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(120.0, 72.0, Math.toRadians(180)));

        ServoTurret.GOAL_X = 60.0;
        ServoTurret.GOAL_Y = 60.0;

        telemetry.addData("Status", "Initialized - Center Turret at 0 deg");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            previousGamepad1.copy(currentGamepad1);
            currentGamepad1.copy(gamepad1);

            follower.update();

            // Press X to switch between 0°/90° bench check and live Hive tracking
            if (currentGamepad1.x && !previousGamepad1.x) {
                autoTrackMode = !autoTrackMode;
            }

            // Press Options to reset starting pose
            if (currentGamepad1.options && !previousGamepad1.options) {
                follower.setPose(new Pose(120.0, 72.0, Math.toRadians(180)));
            }

            if (autoTrackMode) {
                turret.update(follower);

                // D-pad Left/Right adjusts trim by ±1 deg
                if (currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
                    turret.adjustTrim(1.0);
                } else if (currentGamepad1.dpad_right && !previousGamepad1.dpad_right) {
                    turret.adjustTrim(-1.0);
                }
            } else {
                // Press A to toggle between 0° and +90° (verifies direction & 80:27 gear ratio)
                if (currentGamepad1.a && !previousGamepad1.a) {
                    testNinetyDeg = !testNinetyDeg;
                }
                double testAngle = testNinetyDeg ? 90.0 : 0.0;
                turret.aimAtFieldAngle(new Pose(0, 0, 0), Math.toRadians(testAngle), 0.0);
            }

            // Hold B as safety stop
            if (currentGamepad1.b) {
                turret.stop();
            }

            telemetry.addData("Mode (X to switch)", autoTrackMode ? "AUTO-TRACK HIVE" : "BENCH CHECK (A: 0/90 deg)");
            telemetry.addData("Target / Actual (deg)", "%.1f / %.1f", turret.getTargetAngleDegrees(), turret.getTurretAngleDegrees());
            telemetry.addData("Trim (deg)", "%.1f", ServoTurret.TRIM_DEG);
            telemetry.addData("Distance to Hive (ft)", "%.2f", turret.getDistanceToGoal() / 12.0);
            telemetry.update();
        }

        turret.stop();
    }
}