package org.firstinspires.ftc.teamcode.mechbots;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Driver;
import org.firstinspires.ftc.teamcode.LimelightDriver;
import org.firstinspires.ftc.teamcode.Pose;

/*
 * The FTC controller has two types of operation
 * that we need to implement, TeleOp and Autonomous
 * TeleOp is how the drive team operates the robot
 * and is usually pretty simple
 */
@TeleOp(name="MechBotsTeleOp")
public class MechBotsTeleOp extends LinearOpMode {

    /*
     * Speed is in radians per second, so we
     * use the wheel radius to calculate speed
     * from mm/s
     */
    private static final double SPEED = (500) / 52.0;
    private static final double SHOOTER_SPEED = (4100.0 / 60) * 28;

    private DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx intake, sGate, shooter;
    private Servo gate, turret;
    private IMU imu;
    private LimelightDriver llDriver;

    private void drive() {
        /* Use x^3 for better sensitivity in the middle range of the joystick */
        double x = SPEED * -Math.pow(gamepad1.left_stick_y, 3);
        double y = SPEED * Math.pow(gamepad1.left_stick_x, 3);
        double rx = SPEED * Math.pow(gamepad1.right_stick_x, 3);

        /* Mecanum drive equations */
        frontLeft.setVelocity(x + y + rx, AngleUnit.RADIANS);
        frontRight.setVelocity(x - y - rx, AngleUnit.RADIANS);
        backLeft.setVelocity(x - y + rx, AngleUnit.RADIANS);
        backRight.setVelocity(x + y - rx, AngleUnit.RADIANS);
    }

    double normalize(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle <= -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
    private double heading;
    private void runImu() {
        heading = normalize(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
        telemetry.addData("Heading", heading);
    }

    private void runIntake() {
        if(gamepad1.a) {
            intake.setPower(0);
        } else {
            intake.setPower(0.65);
        }
    }

    double pos = 0;
    private void runShooter() {
        if(gamepad2.left_bumper)
            gate.setPosition(0.5);
        else
            gate.setPosition(0);

        if(gamepad2.left_trigger_pressed) {
            /*
             * This just adds a small variance to
             * the shooter control. Using x^1/3
             * on the trigger makes it more
             * sensitive close to 0 (or in our
             * case 0.5 since we shift the graph
             * using x - 0.5)
             */

            shooter.setVelocity(
                    SHOOTER_SPEED + 50 * Math.cbrt(gamepad2.left_trigger - 0.5)
            );
            sGate.setPower(1);
        } else {
            shooter.setPower(0);
            sGate.setPower(0);
        }

        if(gamepad2.right_trigger_pressed) {
            pos -= 0.1 * Math.pow(gamepad2.right_stick_x, 3);
            if(pos > llDriver.MAX_POSITION) {
                pos = llDriver.MAX_POSITION;
            }
            if(pos < llDriver.MIN_POSITION) {
                pos = llDriver.MIN_POSITION;
            }
            llDriver.overrideTargeting(pos);
        } else {
            llDriver.enableTargeting();
        }

        if(gamepad2.aWasPressed()) llDriver.setFiducialSet(LimelightDriver.FiducialSets.BLUE_CLOSE);
        else if(gamepad2.bWasPressed()) llDriver.setFiducialSet(LimelightDriver.FiducialSets.BLUE_FAR);
        else if(gamepad2.xWasPressed()) llDriver.setFiducialSet(LimelightDriver.FiducialSets.RED_CLOSE);
        else if(gamepad2.yWasPressed()) llDriver.setFiducialSet(LimelightDriver.FiducialSets.RED_FAR);
    }
    private void driveGlobal() {
        /* Use x^3 for less sensitivity in the middle range of the joystick */
        double x = -Math.pow(gamepad1.left_stick_y, 3);
        double y = Math.pow(gamepad1.left_stick_x, 3);
        double rx = SPEED * Math.pow(gamepad1.right_stick_x, 3);

        double gx = SPEED * (Math.cos(heading) * x - Math.sin(heading) * y);
        double gy = SPEED * (Math.sin(heading) * x + Math.cos(heading) * y);

        frontLeft.setVelocity(gx + gy + rx, AngleUnit.RADIANS);
        frontRight.setVelocity(gx - gy - rx, AngleUnit.RADIANS);
        backLeft.setVelocity(gx - gy + rx, AngleUnit.RADIANS);
        backRight.setVelocity(gx + gy - rx, AngleUnit.RADIANS);
    }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        /*
         * Get pointers to the motors in the robot
         * The deviceName string is the name we
         * enter in the controller
         */
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        sGate = hardwareMap.get(DcMotorEx.class, "sGate");
        gate = hardwareMap.get(Servo.class, "gate");
        turret = hardwareMap.get(Servo.class, "turret");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        imu = hardwareMap.get(IMU.class, "imu");
        Limelight3A ll = hardwareMap.get(Limelight3A.class, "limelight");
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT
        );
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        intake.setDirection(DcMotorEx.Direction.REVERSE);
        sGate.setDirection(DcMotorEx.Direction.REVERSE);

        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        frontLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        backRight.setDirection(DcMotorEx.Direction.REVERSE);
        frontRight.setDirection(DcMotorEx.Direction.REVERSE);

        frontLeft.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        frontRight.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        backLeft.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        backRight.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);

        frontLeft.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        frontRight.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        backLeft.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        backRight.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        Driver driver = new Driver(
                frontLeft, frontRight, backLeft, backRight,
                imu, telemetry
        );

        llDriver = new LimelightDriver(
                new Pose(0, 3.66/2, 0), DistanceUnit.METER,
                45, -45, 1800, AngleUnit.DEGREES,
                ll, turret, LimelightDriver.FiducialSets.BLUE_CLOSE,
                driver, telemetry
        );

        waitForStart();

        while(opModeIsActive()) {
            runImu();
            if(gamepad1.left_trigger_pressed) {
                intake.setPower(-0.5);
                sGate.setPower(-1);
                shooter.setPower(-0.5);
            } else {
                runIntake();
                runShooter();
            }
            
            if(gamepad1.right_bumper) {
                imu.resetYaw();
            }
            if(gamepad1.right_trigger_pressed) {
                driveGlobal();
            } else {
                drive();
            }
            driver.loop();
            llDriver.loop();
            telemetry.update();
        }
    }
}
