package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

@Config
public class LimelightDriver {
    /* Config variables */
    public static boolean DEBUG = true;
    /* Min and max position in radians, positive = CCW */
    public double MAX_POSITION;
    public double MIN_POSITION;
    public static PIDCoefficients pid = new PIDCoefficients(3, 0, 0);

    /* Instance config variables */
    public double ENCODER_CPR = 537.7;
    public double TURRET_GEAR_RATIO = 1.0 / 2.75;
    public double SERVO_MAX_RANGE = 1800; // Max range in degrees
    /*
     * Speed of turret projectile in meters per second
     * Used for calculating lead angle
     * Set to 0 to disable
     */

    public double PROJECTILE_SPEED = 0;

    private Limelight3A ll;
    private final DcMotorEx turretMotor;
    private final Servo turretServo;
    private final Driver driver;
    private final Telemetry telemetry;
    // 0-centered, radians
    private double position = 0;
    private double targetPosition = 0;
    Pose targetPose;
    private double oldEncoder = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime memTrackTimer = new ElapsedTime();
    private double lastTime = 0;
    private double xIntegral = 0, xDerivative = 0, oldXError = 0;
    private boolean enable = true;

    public enum FiducialSets {
        RED_FAR,
        RED_CLOSE,
        BLUE_CLOSE,
        BLUE_FAR
    }

    private final ArrayList<Integer>[] fiducialSets = new ArrayList[] {
            new ArrayList<>(Arrays.asList(30, 31, 32, 33)),
            new ArrayList<>(Arrays.asList(34, 35, 36, 37)),
            new ArrayList<>(Arrays.asList(38, 39, 40, 41)),
            new ArrayList<>(Arrays.asList(42, 43, 44, 45)),
    };
    private FiducialSets currentFiducialSet;

    private enum LimelightState {
        LL_IDLE,
        LL_TRACK,
        LL_MEM
    }

    private LimelightState state;

    public LimelightDriver(
            Pose startPose, DistanceUnit units,
            double maxPos, double minPos, AngleUnit aUnits,
            Limelight3A limelight, Object turret,
            FiducialSets fiducialSet,
            Driver driver, Telemetry telemetry
    ) {
        this.currentFiducialSet = fiducialSet;
        this.targetPose = new Pose(
                units.toMeters(startPose.x),
                units.toMeters(startPose.y),
                0
        );
        if(turret instanceof DcMotorEx) {
            this.turretMotor = (DcMotorEx) turret;
            this.turretServo = null;
        } else if(turret instanceof Servo) {
            this.turretServo = (Servo) turret;
            this.turretMotor = null;
        } else {
            throw new RuntimeException("Turret must be either a Servo or a DcMotorEx");
        }
        this.driver = driver;
        this.telemetry = telemetry;

        this.MAX_POSITION = aUnits.toRadians(maxPos);
        this.MIN_POSITION = aUnits.toRadians(minPos);

        if(limelight != null) {
            this.ll = limelight;
            ll.pipelineSwitch(0);
            ll.start();
        } else {
            this.ll = null;
        }

        if(turretMotor != null) {
            turretMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            turretMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            turretMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        } else {
            turretServo.setDirection(Servo.Direction.FORWARD);
        }

        loopTimer.reset();

        state = LimelightState.LL_MEM;
    }
    double filter(double a, double b) {
        return 0.2 * a + (1 - 0.2) * b;
    }

    double normalize(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle <= -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    double getPerpendicularVelocity(Pose targetPose, Pose velocity) {
        /* Get distance to target */
        double magnitude = Math.hypot(targetPose.x, targetPose.y);
        if(magnitude < 1e-6) return 0;

        /*
         * Create a unit vector from targetPose
         * A unit vector has a distance of 1
         */
        double ux = targetPose.x / magnitude;
        double uy = targetPose.y / magnitude;

        /*
         * Use the cross product to get velocity
         * perpendicular to the target
        */
        return velocity.y * ux - velocity.x * uy;
    }

    public void overrideTargeting(double targetPosition) {
        enable = false;
        this.targetPosition = targetPosition;
    }

    public void enableTargeting() {
        enable = true;
    }

    public void setFiducialSet(FiducialSets set) {
        currentFiducialSet = set;
    }

    public void loop() {
        LLResult res = null;
        if(ll != null) res = ll.getLatestResult();

        double currentTime = loopTimer.seconds();
        double loopTime = currentTime - lastTime;
        lastTime = currentTime;

        if(turretMotor != null) {
            double encoder = turretMotor.getCurrentPosition();
            position += ((encoder - oldEncoder) / ENCODER_CPR * TURRET_GEAR_RATIO) * 2 * Math.PI;
            position = normalize(position);
            oldEncoder = encoder;
        } else {
            double posCenterPi = turretServo.getPosition() * AngleUnit.DEGREES.toRadians(SERVO_MAX_RANGE);
            position = normalize(posCenterPi - Math.PI);
        }

        if(enable) {
            switch (state) {
                case LL_IDLE:
                    // Just do nothing here
                    break;

                case LL_MEM:
                    if (res != null && res.isValid()) {
                        List<LLResultTypes.FiducialResult> fidRes = res.getFiducialResults();
                        boolean found = false;

                        for (LLResultTypes.FiducialResult fid : fidRes) {
                            if (fiducialSets[currentFiducialSet.ordinal()].contains(fid.getFiducialId())) {
                                found = true;
                                break;
                            }
                        }
                        if (found) {
                            state = LimelightState.LL_TRACK;
                            break;
                        }
                    }

                    Pose currentPose = driver.getCurrentPose();
                    Pose currentVelocity = driver.getCurrentVelocity();

                    double curVelTargetSpace = getPerpendicularVelocity(new Pose(
                            targetPose.x - currentPose.x,
                            targetPose.y - currentPose.y,
                            0
                    ), currentVelocity);

                    double targetAngle = Math.atan2(
                            targetPose.y - currentPose.y,
                            targetPose.x - currentPose.x
                    );
                    if (PROJECTILE_SPEED > 0) targetAngle += Math.asin(
                            Math.max(Math.min(curVelTargetSpace / PROJECTILE_SPEED, 1), -1)
                    );
                    targetAngle = normalize(targetAngle);
                    double currentAngle = normalize(currentPose.heading + position);

                    targetPosition = normalize(position - (currentAngle - targetAngle));

                    if (DEBUG) {
                        telemetry.addData("Memory track target X", targetPose.x);
                        telemetry.addData("Memory track target Y", targetPose.y);
                        telemetry.addData("Memory track target angle", targetAngle);
                        telemetry.addData("Memory track current angle", currentAngle);
                    }

                    // Adjust stored target position for movement
                    targetPose = new Pose(
                            targetPose.x - currentVelocity.x * loopTime,
                            targetPose.y - currentVelocity.y * loopTime,
                            0
                    );
                    break;

                case LL_TRACK:
                    if (res == null || !res.isValid()) {
                        if (memTrackTimer.seconds() > 0.1) {
                            memTrackTimer.reset();
                            // Lost lock, start memory track
                            state = LimelightState.LL_MEM;
                        }
                        break;
                    }

                    List<LLResultTypes.FiducialResult> fidRes = res.getFiducialResults();
                    boolean found = false;

                    for (LLResultTypes.FiducialResult fid : fidRes) {
                        if (fiducialSets[currentFiducialSet.ordinal()].contains(fid.getFiducialId())) {
                            found = true;
                            Position pos = fid.getTargetPoseCameraSpace().getPosition();
                            Pose cur = driver.getCurrentPose();
                            double a = cur.heading + position;
                            targetPose = new Pose(
                                    cur.x + pos.z * Math.cos(a) + pos.x * Math.sin(a),
                                    cur.y + pos.z * Math.sin(a) - pos.x * Math.cos(a),
                                    0
                            );
                            targetPosition = normalize(
                                    position - AngleUnit.DEGREES.toRadians(fid.getTargetXDegrees())
                            );
                            break;
                        }
                    }

                    if (!found) {
                        if (memTrackTimer.seconds() > 0.1) {
                            memTrackTimer.reset();
                            // Lost lock, start memory track
                            state = LimelightState.LL_MEM;
                        }
                        break;
                    }

                    memTrackTimer.reset();
                    break;
            }
        }

        if(targetPosition > MAX_POSITION) {
            targetPosition = MAX_POSITION;
        }
        if(targetPosition < MIN_POSITION) {
            targetPosition = MIN_POSITION;
        }

        double xError = normalize(targetPosition - position);

        xIntegral += xError * loopTime;

        if(loopTime > 1e-8) xDerivative = filter((xError - oldXError) / loopTime, xDerivative);
        else xDerivative = 0;

        double xUt = pid.p * xError + pid.i * xIntegral + pid.d * xDerivative;

        oldXError = xError;

        if (turretMotor != null) {
            turretMotor.setVelocity(xUt / TURRET_GEAR_RATIO, AngleUnit.RADIANS);
        } else {
            double nextPosition = normalize(position + xUt * loopTime);
            if(nextPosition > MAX_POSITION) {
                targetPosition = MAX_POSITION;
            }
            if(targetPosition < MIN_POSITION) {
                targetPosition = MIN_POSITION;
            }
            double posCenterPi = nextPosition + Math.PI;
            double fracPos = posCenterPi / AngleUnit.DEGREES.toRadians(SERVO_MAX_RANGE);
            turretServo.setPosition(fracPos);
        }
        if(DEBUG) {
            telemetry.addData("Angle error", xError);
            telemetry.addData("PID out", xUt);
            telemetry.addData("PID integral", xIntegral);
            telemetry.addData("PID derivative", xDerivative);
            telemetry.addData("Position", position);
            telemetry.addData("Loop time", loopTime);
        }

        telemetry.addData("Fiducial set", currentFiducialSet);
        telemetry.addData("State", state);
    }
}
