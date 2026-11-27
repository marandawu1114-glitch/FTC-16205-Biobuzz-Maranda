package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.arcrobotics.ftclib.controller.PIDController;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class ShooterTesting extends LinearOpMode {

    // --- 1. PEDRO PATHING & HIVE COORDINATES (in inches on a 144" x 144" field) ---
    private Follower follower;

    // Update these to match your alliance's Hive center coordinates on the field
    private static final double HIVE_X = 72.0;
    private static final double HIVE_Y = 72.0;
    public static double p = 0.005, i = 0.0, d = 0.0;
    public static double f = 0.00041;
    private PIDController controller = new PIDController(p, i, d);

    // Linear regression from test data: y = 100 * distanceFeet + 1650
    private static final double SLOPE_A = 100.0;
    private static final double INTERCEPT_B = 1250.0;

    //target velocity.
    public static int target_velocity = 1500;
    private int velocityOffset = 0; // Persistent D-pad trim (not overwritten by loop)

    final int INCREMENT = 50;

    final int MAX_VELOCITY = 2500;

    private DcMotorEx outtakemotor, transfer, intake, frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive;
    private Servo hoodservo;
    private IMU imu;

    @Override
    public void runOpMode() {
        Gamepad currentGamepad1 = new Gamepad();
        Gamepad previousGamepad1 = new Gamepad();
        hoodservo = hardwareMap.get(Servo.class, "hoodservo");
        outtakemotor = hardwareMap.get(DcMotorEx.class, "outtakemotor");
        double hoodposition = 0.5;
        hoodservo.setPosition(hoodposition);
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        //frontLeftDrive = hardwareMap.get(DcMotorEx.class, "fL");
        //frontRightDrive = hardwareMap.get(DcMotorEx.class, "fR");
        //backLeftDrive = hardwareMap.get(DcMotorEx.class, "bL");
        //backRightDrive = hardwareMap.get(DcMotorEx.class, "bR");
        // double botHeading, rotX, rotY, denominator, x, y, rx;
        //imu = hardwareMap.get(IMU.class, "imu");
        //IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
        //      RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
        //    RevHubOrientationOnRobot.UsbFacingDirection.UP));
        //imu.initialize(parameters);

        /*frontLeftDrive.setDirection(DcMotorEx.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotorEx.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotorEx.Direction.FORWARD);
        backRightDrive.setDirection(DcMotorEx.Direction.FORWARD);*/
        // --- PEDRO PATHING LOCALIZER INITIALIZATION ---
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(120.0, 72.0, Math.toRadians(180)));

        waitForStart();
        while (opModeIsActive()) {
            previousGamepad1.copy(currentGamepad1);
            currentGamepad1.copy(gamepad1);

            //if (currentGamepad1.options) {
            //imu.resetYaw();
            //}

// Update Pinpoint position (does NOT drive the motors unless follow/hold is called)
            follower.update();

// Read live field coordinates in inches (Pedro Pathing 3.0.1 syntax)
            double robotX = follower.pose().x();
            double robotY = follower.pose().y();

// Distance to the Hive
            double distanceInches = Math.hypot(robotX - HIVE_X, robotY - HIVE_Y);
            double distanceFeet = distanceInches / 12.0;
            //target_velocity = Math.max(0, Math.min(MAX_VELOCITY, (int) Math.round(SLOPE_A * distanceFeet + INTERCEPT_B)));
            int autoVelocity = (int) Math.round(SLOPE_A * distanceFeet + INTERCEPT_B);

            target_velocity = Math.max(0, Math.min(MAX_VELOCITY, autoVelocity + velocityOffset));
            controller.setPID(p, i, d);
            double flywheelVelo = outtakemotor.getVelocity();
            double pid = controller.calculate(flywheelVelo, target_velocity);
            //double feedforward = 0.01 * flywheelVelo;
            double feedforward = f * target_velocity;
            double power = pid + feedforward;

            //when right trigger is pressed
            if (currentGamepad1.right_trigger > 0.3) {
                outtakemotor.setPower(Math.max(0.0, Math.min(1.0, power)));
            } else {
                outtakemotor.setPower(0.0);
                controller.reset();
            }

            //d_pad velocity increment code
            if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
                velocityOffset += INCREMENT;
            } else if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
                velocityOffset -= INCREMENT;
            }
            //hood servo gamepad code___________
            if (currentGamepad1.dpad_right && !previousGamepad1.dpad_right) {
                hoodposition = Math.min(1.0, hoodposition + 0.1);
            }
            if (currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
                hoodposition = Math.max(0.0, hoodposition - 0.1);
            }
            hoodservo.setPosition(hoodposition);
            //intake
            if (currentGamepad1.left_trigger > 0.3) {
                intake.setPower(-1);
                transfer.setPower(1);
            } else if (currentGamepad1.left_bumper) {
                intake.setPower(0.5);
                transfer.setPower(0);
            } else {
                intake.setPower(0);
                transfer.setPower(0);

            }
            telemetry.addData("Pose (X, Y)", "%.1f, %.1f", robotX, robotY);
            telemetry.addData("Distance to Hive (ft)", "%.2f", distanceFeet);
            telemetry.addData("Hood Position:", hoodposition);
            telemetry.addData("Outtake Power:", Math.max(0.0, Math.min(1.0, power)));
            telemetry.addData("Target Velocity (ticks/s)", target_velocity);
            telemetry.addData("Actual Velocity (ticks/s)", flywheelVelo);
            telemetry.update();

            //CALLING MOVE ROBOT METHOD!
            /* y = -gamepad1.left_stick_y;     // forward/back
            x = gamepad1.left_stick_x;      // strafe
            rx = gamepad1.right_stick_x * 0.8;  // rotation
            botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
            // Strafing correction
            rotX *= 1.11;
            moveRobot(rotY, rotX, rx);

            }
        // MOTOR SHUTDOWN CODE
        outtakemotor.setPower(0);
        intake.setPower(0);

        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
        }

        //DRIVING CODE!!!!!!!
    public void moveRobot(double x, double y, double yaw) {
        // Calculate wheel powers.
        double frontLeftPower    =  x + y + yaw;
        double frontRightPower   =  x - y - yaw;
        double backLeftPower     =  x - y + yaw;
        double backRightPower    =  x + y - yaw;

        // Normalize wheel powers to be less than 1.0
        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        // Send powers to the wheels.
        frontLeftDrive.setPower(frontLeftPower);
        frontRightDrive.setPower(frontRightPower);
        backLeftDrive.setPower(backLeftPower);
        backRightDrive.setPower(backRightPower);
             */
        }
    }
}