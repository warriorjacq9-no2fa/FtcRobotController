package org.firstinspires.ftc.teamcode.turbo;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Driver;
import org.firstinspires.ftc.teamcode.LimelightDriver;
import org.firstinspires.ftc.teamcode.Pose;
import org.firstinspires.ftc.teamcode.commands.DriveCommand;
import org.firstinspires.ftc.teamcode.commands.WaitCommand;

@Autonomous(name = "TurboAuto")
public class TurboAuto extends OpMode {

    private Driver driver;
    private LimelightDriver limelightDriver;
    private AutoState state;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        state = AutoState.INIT;

        DcMotorEx frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        DcMotorEx backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        DcMotorEx backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        Servo turret = hardwareMap.get(Servo.class, "turret");
        IMU imu = hardwareMap.get(IMU.class, "imu");

        Limelight3A ll = hardwareMap.get(Limelight3A.class, "limelight");

        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
        );
        imu.initialize(new IMU.Parameters(orientationOnRobot));
        imu.resetYaw();

        frontLeft.setDirection(DcMotorEx.Direction.FORWARD);
        frontRight.setDirection(DcMotorEx.Direction.REVERSE);
        backLeft.setDirection(DcMotorEx.Direction.FORWARD);
        backRight.setDirection(DcMotorEx.Direction.REVERSE);

        driver = new Driver(frontLeft, frontRight, backLeft, backRight, imu, telemetry);
        limelightDriver = new LimelightDriver(
                new Pose(3.66 / 2, 0, 0), DistanceUnit.METER,
                90, -90, 300, AngleUnit.DEGREES,
                ll, turret, LimelightDriver.FiducialSets.BLUE_CLOSE,
                driver, telemetry
        );

        telemetry.addLine("Initialized auto");
        telemetry.update();
    }

    @Override
    public void loop() {
        switch (state) {
            case INIT:
                driver.doCommand(new DriveCommand(
                        new Pose(1, 12, 0),
                        AngleUnit.DEGREES, DistanceUnit.INCH,
                        driver
                ));
                driver.doCommand(new WaitCommand(1));
                state = AutoState.WAIT;
                break;

            case WAIT:
                if (driver.isCommandsEmpty())
                    state = AutoState.COMPLETE;
                break;

            case COMPLETE:
                telemetry.addLine("Done");
                break;
        }
        driver.loop();
        limelightDriver.loop();
        telemetry.update();
    }

    private enum AutoState {
        INIT,
        WAIT,
        COMPLETE
    }
}
