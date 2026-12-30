package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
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
    /*
     * Speed of turret projectile in meters per second
     * Used for calculating lead angle
     * Set to 0 to disable
     */

    public static double PROJECTILE_SPEED = 0;
    public static double TURRET_GEAR_RATIO = 1.0 / 2.75;
    public static boolean DEBUG = true;
    private final Limelight3A ll;
    private final Servo turret;
    private final Driver driver;
    private final Telemetry telemetry;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime memTrackTimer = new ElapsedTime();
    private final ArrayList<Integer>[] fiducialSets = new ArrayList[]{
            new ArrayList<>(Arrays.asList(30, 31, 32, 33)),
            new ArrayList<>(Arrays.asList(34, 35, 36, 37)),
            new ArrayList<>(Arrays.asList(38, 39, 40, 41)),
            new ArrayList<>(Arrays.asList(42, 43, 44, 45)),
    };
    /* Instance config variables */
    public double MAX_POSITION;
    public double MIN_POSITION;
    public double SERVO_MAX_RANGE;
    Pose targetPose;
    private double targetPosition = 0;
    private double lastTime = 0;
    private boolean enable = true;
    private FiducialSets currentFiducialSet;
    private LimelightState state;

    public LimelightDriver(
            Pose startPose, DistanceUnit units,
            double maxPos, double minPos, double servoMax, AngleUnit aUnits,
            Limelight3A limelight, Servo turret,
            FiducialSets fiducialSet,
            Driver driver, Telemetry telemetry
    ) {
        this.currentFiducialSet = fiducialSet;
        this.targetPose = new Pose(
                units.toMeters(startPose.x),
                units.toMeters(startPose.y),
                0
        );
        this.turret = turret;
        this.driver = driver;
        this.telemetry = telemetry;

        this.MAX_POSITION = aUnits.toRadians(maxPos);
        this.MIN_POSITION = aUnits.toRadians(minPos);
        this.SERVO_MAX_RANGE = aUnits.toRadians(servoMax);

        if (limelight != null) {
            this.ll = limelight;
            ll.pipelineSwitch(0);
            ll.start();
        } else {
            this.ll = null;
        }

        turret.setDirection(Servo.Direction.FORWARD);

        loopTimer.reset();

        state = LimelightState.LL_MEM;
    }

    double normalize(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle <= -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    double getPerpendicularVelocity(Pose targetPose, Pose velocity) {
        /* Get distance to target */
        double magnitude = Math.hypot(targetPose.x, targetPose.y);
        if (magnitude < 1e-6) return 0;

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
        if (ll != null) res = ll.getLatestResult();

        double currentTime = loopTimer.seconds();
        double loopTime = currentTime - lastTime;
        lastTime = currentTime;

        if (enable) {
            switch (state) {
                case LL_IDLE:
                    // Just do nothing here
                    break;

                case LL_MEM: {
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
                            memTrackTimer.reset();
                            state = LimelightState.LL_TRACK;
                            break;
                        }
                    }

                    Pose currentPose = driver.getCurrentPose(AngleUnit.RADIANS, DistanceUnit.METER);
                    Pose currentVelocity = driver.getCurrentVelocity(AngleUnit.RADIANS, DistanceUnit.METER);

                    double curVelTargetSpace = getPerpendicularVelocity(new Pose(
                            targetPose.x - currentPose.x,
                            targetPose.y - currentPose.y,
                            0
                    ), currentVelocity);
                    double leadAngleAdjustment = (PROJECTILE_SPEED > 0) ? Math.asin(
                            Math.max(Math.min(curVelTargetSpace / PROJECTILE_SPEED, 1), -1)
                    ) : 0;

                    double targetAngle = Math.atan2(
                            targetPose.y - currentPose.y,
                            targetPose.x - currentPose.x
                    );

                    targetPosition = normalize(
                            targetAngle
                                    - currentPose.heading
                                    - leadAngleAdjustment
                    );

                    if (DEBUG) {
                        telemetry.addData("Memory track target X", targetPose.x);
                        telemetry.addData("Memory track target Y", targetPose.y);
                        telemetry.addData("Memory track target angle", targetAngle);
                    }
                    break;
                }

                case LL_TRACK: {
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
                            memTrackTimer.reset();
                            Position pos = fid.getTargetPoseCameraSpace().getPosition();

                            Pose currentPose = driver.getCurrentPose(AngleUnit.RADIANS, DistanceUnit.METER);
                            Pose currentVelocity = driver.getCurrentVelocity(AngleUnit.RADIANS, DistanceUnit.METER);

                            double a = currentPose.heading + targetPosition;
                            targetPose = new Pose(
                                    currentPose.x + pos.z * Math.cos(a) + pos.x * Math.sin(a),
                                    currentPose.y + pos.z * Math.sin(a) - pos.x * Math.cos(a),
                                    0
                            );

                            double curVelTargetSpace = getPerpendicularVelocity(new Pose(
                                    targetPose.x - currentPose.x,
                                    targetPose.y - currentPose.y,
                                    0
                            ), currentVelocity);
                            double leadAngleAdjustment = (PROJECTILE_SPEED > 0) ? Math.asin(
                                    Math.max(Math.min(curVelTargetSpace / PROJECTILE_SPEED, 1), -1)
                            ) : 0;

                            targetPosition = normalize(
                                    targetPosition
                                            - AngleUnit.DEGREES.toRadians(fid.getTargetXDegrees())
                                            - leadAngleAdjustment
                            );
                            break;
                        }
                    }

                    if (!found && memTrackTimer.seconds() > 0.1) {
                        // Lost lock, start memory track
                        memTrackTimer.reset();
                        state = LimelightState.LL_MEM;
                    }
                    break;
                }
            }
        }

        if (targetPosition > MAX_POSITION) {
            targetPosition = MAX_POSITION;
        }
        if (targetPosition < MIN_POSITION) {
            targetPosition = MIN_POSITION;
        }

        double servoPosition = 0.5
                + targetPosition / (SERVO_MAX_RANGE * TURRET_GEAR_RATIO);

        servoPosition = Math.max(0, Math.min(1, servoPosition));

        turret.setPosition(servoPosition);

        if (DEBUG) {
            telemetry.addData("Target position", targetPosition);
            telemetry.addData("Servo position", servoPosition);
            telemetry.addData("Loop time", loopTime);
        }

        telemetry.addData("Fiducial set", currentFiducialSet);
        telemetry.addData("State", state);
    }

    public enum FiducialSets {
        RED_FAR,
        RED_CLOSE,
        BLUE_CLOSE,
        BLUE_FAR
    }

    private enum LimelightState {
        LL_IDLE,
        LL_TRACK,
        LL_MEM
    }
}
