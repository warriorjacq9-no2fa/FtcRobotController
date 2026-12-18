package org.firstinspires.ftc.teamcode.mechbots.autonomousprograms;


import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

//Talk to Lily if you want to know where "position A" is on the field. They made it up. Eventually they'll get to telling everyone.

@Autonomous(name="MechBotsAutoLily")
public class MechBotsAutoLily extends OpMode {

    //speed = ?
    //set up intake to maybe get balls in auto
    //imu ?
    private double timeToExecute;
    private DcMotorEx frontRight = null;
    private DcMotorEx frontLeft = null;
    private DcMotorEx backRight = null;
    private DcMotorEx backLeft = null;

    private DcMotorEx shooter = null;

    private DcMotorEx sGate = null;
    private final ElapsedTime timer = new ElapsedTime();

    //Should this be a state machine? I don't know. Is it going to be a state machine? Yeah, unless someone tells me no.

    private enum Position {
        A,
        B,
        C,
        D,
        SHOOTANDPARK,
        DONE
    }

    private enum AutoState {
        DRIVE,
        SHOOT,
        PARK
    }

    public enum RobotType {
        TESTGUY,
        MAINBOT
    }

    private Position positionState = Position.A;
    private AutoState state = AutoState.DRIVE;

    private RobotType robotType = RobotType.MAINBOT;

    @Override
    public void init_loop() {
        if (gamepad1.b) {
            robotType = RobotType.TESTGUY;
        } else if (gamepad1.a) {
            robotType = RobotType.MAINBOT;
        }
        if (gamepad1.left_bumper) {
            positionState = Position.A;
        } else if (gamepad1.left_trigger_pressed) {
            positionState = Position.B;
        } else if (gamepad1.right_bumper) {
            positionState = Position.C;
        } else if (gamepad1.right_trigger_pressed) {
            positionState = Position.D;
        }

        telemetry.addData("Selected Robot Type: ", robotType);
        telemetry.addLine("A (cross) for MAINBOT, B (circle) for TESTGUY");
        telemetry.addData("Selected Position: ", positionState);
        telemetry.addLine("LB for posA, LT for posB, RB for posC, RT for posD");
    }


    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");

        //!!!! Not yet certain what these will need to be set to for Real Bot, but for Test Guy #1 it's FR: R, BR: F, FL: F, BL: R
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);

        frontRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        frontLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        try {
            shooter = hardwareMap.get(DcMotorEx.class, "shooter");
            sGate = hardwareMap.get(DcMotorEx.class, "sGate");
        } catch (Exception e) {}
    }

    public void start() {
        timer.reset();
    }

    //Drive function. 'a' is for forward, 'b' is for strafe, 'c' is for turn. Positive goes right, negative goes left (I think).
    public void drive(double forward, double strafe, double turn) {
        frontLeft.setPower(forward + strafe + turn);
        frontRight.setPower(forward - strafe - turn);
        backLeft.setPower(forward - strafe + turn);
        backRight.setPower(forward + strafe - turn);
    }

    public void shootPrep() {
        try {
            shooter.setPower(-0.6);
        } catch (Exception e) {}
    }

    public void shoot() {
        try {
            sGate.setPower(-0.4);
        } catch (Exception e) {}
    }

    public boolean shootAndPark() {
        switch (state) {
            case SHOOT:
                if (timer.seconds() < 2) {
                    shootPrep();
                    telemetry.addLine("SHOOT PREP in progress...");
                    telemetry.update();
                } else if (timer.seconds() < 4) {
                    shoot();
                    telemetry.addLine("SHOOT in progress...");
                    telemetry.update();
                } else {
                    telemetry.addLine("SHOT");
                    telemetry.update();
                    state = AutoState.PARK;
                    timeToExecute += timer.seconds();
                    timer.reset();
                }
                return false;

            case PARK:
                double turnTime = (robotType == RobotType.MAINBOT) ? 2.0 : 2.5;
                double turnVelocity = (robotType == RobotType.MAINBOT) ? 0.11 : 0.09;
                //Turns left while moving away from the wall
                //Real Bot (14 wide * 15 long) --> timer: 2.2, a: 0.11, b: 0.0, c: -0.2
                //Test Guy #1 (18 wide * 17 long) --> timer: 2.7, a: 0.09, b: 0.0, c: -0.2
                if (timer.seconds() < turnTime) {
                    drive(turnVelocity, 0.0, -0.2);
                    telemetry.addLine("TURN in progress...");
                    telemetry.update();
                } else if (timer.seconds() < (9.5 + turnTime)) {
                    drive(-0.2, 0.0, 0.0);
                    telemetry.addLine("PARK in progress...");
                    telemetry.update();
                } else {
                    drive(0.0, 0.0, 0.0);
                    telemetry.addLine("PARKED");
                    telemetry.update();
                    return true;
                }
                return false;
        }
        return true;
    }

    public boolean runCaseA() {
        timeToExecute = 0.0;
        if (timer.seconds() < 0.5) {
            drive(0.0, 0.0, 0.0);
            telemetry.addLine("DRIVE in progress...");
            telemetry.update();
            return false;
        } else {
            timeToExecute += timer.seconds();
            timer.reset();
            return true;
        }
    }

    public boolean runCaseB() {
        timeToExecute = 0.0;
        double turnTime = (robotType == RobotType.MAINBOT) ? 2.0 : 2.5;
        double turnVelocity = (robotType == RobotType.MAINBOT) ? 0.11 : 0.09;
        if (timer.seconds() < turnTime) {
            drive(turnVelocity, 0.0, -0.2);
            telemetry.addLine("TURN in progress...");
            telemetry.update();
            return false;
        }
        else if (timer.seconds() < (8 + turnTime)) {
            drive(0.2, 0.0, 0.0);
            telemetry.addLine("DRIVE in progress...");
            telemetry.update();
            return false;
        }
        else if (timer.seconds() < (8 + turnTime + turnTime)) {
            drive(-turnVelocity, 0.0, 0.2);
            telemetry.addLine("TURN in progress...");
            telemetry.update();
            return false;
        }
        else {
            timeToExecute += timer.seconds();
            timer.reset();
            return true;
        }
    }

    public boolean runCaseC() {
        timeToExecute = 0.0;
        double turnTime = (robotType == RobotType.MAINBOT) ? 2.0 : 2.5;
        double turnVelocity = (robotType == RobotType.MAINBOT) ? 0.11 : 0.09;
        if (timer.seconds() < 2) {
            drive(0.0, -0.2, 0.0);
            telemetry.addLine("STRAFE in progress...");
            telemetry.update();
            return false;
        }
        else if (timer.seconds() < (8 + 2)) {
            drive(0.2, 0.0, 0.0);
            telemetry.addLine("DRIVE in progress...");
            telemetry.update();
            return false;
        }
        else if (timer.seconds() < (8 + 2 + turnTime)) {
            drive(-turnVelocity, 0.0, 0.2);
            telemetry.addLine("TURN in progress...");
            telemetry.update();
            return false;
        }
        else {
            timeToExecute += timer.seconds();
            timer.reset();
            return true;
        }
    }

    public boolean runCaseD() {
        timeToExecute = 0.0;
        double turnTime = (robotType == RobotType.MAINBOT) ? 2.0 : 2.5;
        double turnVelocity = (robotType == RobotType.MAINBOT) ? 0.11 : 0.09;
        if (timer.seconds() < 2) {
            drive(0.2, 0.0, 0.0);
            telemetry.addLine("DRIVE in progress...");
            telemetry.update();
            return false;
        }
        else if (timer.seconds() < (2 + 4)) {
            drive(0.0, -0.2, 0.0);
            telemetry.addLine("STRAFE in progress...");
            telemetry.update();
            return false;
        }
        else if (timer.seconds() < (2 + 4 + 10)) {
            drive(0.2, 0.0, 0.0);
            telemetry.addLine("DRIVE in progress...");
            telemetry.update();
            return false;
        }
        else if (timer.seconds() < (2 + 4 + 10 + turnTime)) {
            drive(turnVelocity, 0.0, 0.2);
            telemetry.addLine("TURN in progress...");
            telemetry.update();
            return false;
        }
        else if (timer.seconds() < (2 + 4 + 10 + turnTime + 6)) {
            drive(0.2, 0.0, 0.0);
            telemetry.addLine("DRIVE in progress...");
            telemetry.update();
            return false;
        }
        else if (timer.seconds() < (22 + turnTime + turnTime)) {
            drive(-turnVelocity, 0.0, 0.2);
            telemetry.addLine("TURN in progress...");
            telemetry.update();
            return false;
        }
        else {
            timeToExecute += timer.seconds();
            timer.reset();
            return true;
        }
    }

    //The length of time it is in each state needs to be figured out through testing to make it work as intended!!!
    //Talk to Lily in real life if you wanna ask about how they estimated what powers or times would work to make things do good
    //!!!Some of the calculations used track width and length so you need to alter things based on whether you're using the 14*15 inch real bot or the 18*17 inch test guy
    public void loop() {
        telemetry.addData("Current position: ", positionState);
        telemetry.addData("Current state: ", state);
        telemetry.addData("Timer: ", timer.seconds());

        switch (positionState) {
            case A:
                boolean doneA = runCaseA();
                telemetry.addData("done? ", doneA);
                if (doneA) {
                    positionState = Position.SHOOTANDPARK;
                }
                break;

            case B:
                boolean doneB = runCaseB();
                telemetry.addData("done? ", doneB);
                if (doneB) {
                    positionState = Position.SHOOTANDPARK;
                }
                break;

            case C:
                boolean doneC = runCaseC();
                telemetry.addData("done? ", doneC);
                if (doneC) {
                    positionState = Position.SHOOTANDPARK;
                }
                break;

            case D:
                boolean doneD = runCaseD();
                telemetry.addData("done? ", doneD);
                if (doneD) {
                    positionState = Position.SHOOTANDPARK;
                }
                break;

            case SHOOTANDPARK:
                boolean done1 = shootAndPark();
                if (done1) {
                    positionState = Position.DONE;
                    timeToExecute += timer.seconds();
                }
                break;

            case DONE:
                telemetry.addLine("Time Taken to Execute: " + timeToExecute);
                telemetry.addLine("DONE!");


        }
    }
}

