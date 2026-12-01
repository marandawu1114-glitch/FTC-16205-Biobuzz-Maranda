package org.firstinspires.ftc.teamcode.pedro;

import com.arcrobotics.ftclib.controller.PIDController;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "TeleOpBiobuzz")
public class TeleOp16205Drivecode extends LinearOpMode {

    private Follower follower;
    private ServoTurret turret;
    private Gate gate;
    private boolean rampUp = false;

    // Flywheel variables
    private static final double SLOPE_A = 52.46; // Original: 52.46
    private static final double INTERCEPT_B = 1291.60; // Original: 1291.60

    // Hood variables
    private static final double HOOD_A = 0.0277; // Original: 0.0277
    private static final double HOOD_B = -0.1163; // Original: -0.1163
    private static final double HOOD_C = 0.4404; // Original: 0.4404
    private static final double MIN_HOOD_POS = 0.30;
    private static final double MAX_HOOD_POS = 0.65;

    public static double p = 0.004, i = 0.0, d = 0;
    public static double f = 0.00048;
    private PIDController controller = new PIDController(p, i, d);

    private static int target_velocity = 1480;
    private int velocityOffset = 0;
    final int MAX_VELOCITY = 2300;
    final int INCREMENT = 20;

    private double hoodOffset = 0.0;
    private double targetHood;

    private DcMotorEx intake, transfer, frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive, outtakemotor;
    private Servo hoodservo, rampservo;
    private boolean isFiring = false;
    private IMU imu;
    double power = 0.0;

    @Override
    public void runOpMode() {

        Gamepad currentGamepad1 = new Gamepad();
        Gamepad previousGamepad1 = new Gamepad();

        frontLeftDrive = hardwareMap.get(DcMotorEx.class, "fL");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "fR");
        backLeftDrive = hardwareMap.get(DcMotorEx.class, "bL");
        backRightDrive = hardwareMap.get(DcMotorEx.class, "bR");

        outtakemotor = hardwareMap.get(DcMotorEx.class, "outtakemotor");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        hoodservo = hardwareMap.get(Servo.class, "hoodservo");
        rampservo = hardwareMap.get(Servo.class, "ramp");

        hoodservo.setPosition(0.46);
        rampservo.setPosition(1.0);

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(parameters);

        frontLeftDrive.setDirection(DcMotorEx.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotorEx.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotorEx.Direction.FORWARD);
        backRightDrive.setDirection(DcMotorEx.Direction.FORWARD);

        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(8.672, 103.9427, Math.toRadians(270)));

        turret = new ServoTurret();
        turret.init(hardwareMap);
        gate = new Gate(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        double botHeading, rotX, rotY, x, y, rx;

        waitForStart();

        while (opModeIsActive()) {

            previousGamepad1.copy(currentGamepad1);
            currentGamepad1.copy(gamepad1);

            if (follower.pose().y() >= 70.0) {
                ServoTurret.GOAL_X = 60.0;
                ServoTurret.GOAL_Y = 80.0;
            } else {
                ServoTurret.GOAL_X = 60.0;
                ServoTurret.GOAL_Y = 60.0;
            }

            if (currentGamepad1.options && !previousGamepad1.options) {
                //follower.setPose(new Pose(8.672, 103.9427, Math.toRadians(270)));
                follower.setPose(new Pose(6, 130, Math.toRadians(90)));  //Dec 1, 2026
            }

            /*--------------------
            OUTTAKE MOTOR CODE
            ---------------------*/
            follower.update();
            turret.update(follower);

            double robotX = follower.pose().x();
            double robotY = follower.pose().y();
            double distanceInches = Math.hypot(robotX - ServoTurret.GOAL_X, robotY - ServoTurret.GOAL_Y);
            double distanceFeet = distanceInches / 12.0;
            int autoVelocity = (int) Math.round(SLOPE_A * distanceFeet + INTERCEPT_B);
            target_velocity = Math.max(0, Math.min(MAX_VELOCITY, autoVelocity + velocityOffset));

            double flywheelVelo = outtakemotor.getVelocity();
            double feedforward = f * target_velocity;


            if (currentGamepad1.left_bumper) {
                controller.setPID(p, i, d);
                double pid = controller.calculate(flywheelVelo, target_velocity);
                power = Math.max(0.0, Math.min(1.0, pid + feedforward));
            } else {
                controller.reset();
            }

            /*--------------------------------------------------
            RAMP TOGGLE (A Button)
            ---------------------------------------------------*/
            if (currentGamepad1.a && !previousGamepad1.a) {
                rampUp = !rampUp;
            }
            if (rampUp) {
                rampservo.setPosition(0.05);
            } else {
                rampservo.setPosition(0.9);
            }

            /*--------------------------------------------------
            INTAKE (Right Bumper) & SHOOTER (Left Bumper)
            ---------------------------------------------------*/
            if (currentGamepad1.right_bumper) {
                if (currentGamepad1.left_bumper) {
                    // Both bumpers: spin shooter, open gate, and feed
                    isFiring = true;
                    outtakemotor.setPower(power);
                    intake.setPower(-1.0);
                    transfer.setPower(0.8);
                    gate.gateOpen();
                } else {
                    // Right bumper only: intake only
                    isFiring = false;
                    outtakemotor.setPower(0.0);
                    intake.setPower(-1.0);
                    transfer.setPower(0.4);
                    gate.gateClosed();
                }
            } else {
                if (currentGamepad1.left_bumper) {
                    // Left bumper only: spin up shooter & open gate
                    isFiring = true;
                    outtakemotor.setPower(power);
                    intake.setPower(0.0);
                    transfer.setPower(0.0);
                    gate.gateOpen();
                } else {
                    // Neither bumper: stop everything
                    isFiring = false;
                    gate.gateClosed();
                    intake.setPower(0.0);
                    transfer.setPower(0.0);
                    outtakemotor.setPower(0.0);
                }
            }

            // D-pad velocity trim for outtake motor
            if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
                velocityOffset += INCREMENT;
            } else if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
                velocityOffset -= INCREMENT;
            }

            // Hood servo control
            if (currentGamepad1.dpad_right && !previousGamepad1.dpad_right) {
                hoodOffset += 0.03;
            } else if (currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
                hoodOffset -= 0.03;
            }


            double autoHood = (HOOD_A * distanceFeet * distanceFeet) + (HOOD_B * distanceFeet) + HOOD_C;
            targetHood = Math.max(MIN_HOOD_POS, Math.min(MAX_HOOD_POS, autoHood + hoodOffset));
            hoodservo.setPosition(targetHood);


            // Field-centric Mecanum drive
            y = -gamepad1.left_stick_y;     // forward/back
            x = gamepad1.left_stick_x;      // strafe
            rx = gamepad1.right_stick_x * 0.8;  // rotation
            botHeading = follower.pose().heading();
            rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
            rotX *= 1.11;

            moveRobot(rotY, rotX, rx);

            telemetry.addData("Pose (X, Y)", "%.1f, %.1f", robotX, robotY);
            telemetry.addData("Distance to Hive (ft)", "%.2f", distanceFeet);
            telemetry.addData("Ramp Up", rampUp);
            telemetry.addData("Hood Position", "%.2f", targetHood);
            telemetry.addData("Outtake Power", "%.2f", outtakemotor.getPower());
            telemetry.addData("Target Velocity (ticks/s)", target_velocity);
            telemetry.addData("Actual Velocity (ticks/s)", "%.1f", flywheelVelo);
            telemetry.addData("Target / Actual (deg)", "%.1f / %.1f", turret.getTargetAngleDegrees(), turret.getTurretAngleDegrees());
            telemetry.update();
        }

        // Stop all motors cleanly on OpMode stop
//        outtakemotor.setPower(0);
//        intake.setPower(0);
//        transfer.setPower(0);
//        frontLeftDrive.setPower(0);
//        frontRightDrive.setPower(0);
//        backLeftDrive.setPower(0);
//        backRightDrive.setPower(0);
//        turret.stop();
    }

    public void moveRobot(double x, double y, double yaw) {
        double frontLeftPower  = x + y + yaw;
        double frontRightPower = x - y - yaw;
        double backLeftPower   = x - y + yaw;
        double backRightPower  = x + y - yaw;

        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);
    }
}