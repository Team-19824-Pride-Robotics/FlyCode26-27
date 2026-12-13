package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.util.InterpLUT;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.List;

@Configurable
@TeleOp(name="Fly Code v5")
public class Flycode_v5 extends LinearOpMode {

    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor FL = null;
    private DcMotor BL = null;
    private DcMotor FR = null;
    private DcMotor BR = null;

    private DcMotor intake;
    private DcMotor transfer;
    private DcMotorEx flywheel;
    public Servo blocker;
    public Servo flower;
    private Limelight3A limelight;

    public static double blockerUP = 0.5;
    public static double blockerDOWN = 0.36;
    public static double flowerUP = 0.74;
    public static double flowerDOWN = 0.20;

    public static int shootingSpeed = 1500;
    public static int idleSpeed = 750;
    public static int offSpeed = 0;

    // --- Custom Flywheel PIDF Gains for setPower() (@Configurable) ---
    // flywheelF ~= 1.0 / maxFreeSpeedTicksPerSec (e.g. 1.0 / 2400 ~= 0.00042)
    public static double flywheelP = 0.0015;
    public static double flywheelI = 0.0;
    public static double flywheelD = 0.0;
    public static double flywheelF = 0.00042;
    public static double flywheelIntegralZone = 250.0;

    private final ElapsedTime pidTimer = new ElapsedTime();
    private double integralSum = 0.0;
    private double lastError = 0.0;
    private double lastTargetVel = 0.0;

    // --- Live-Tunable InterpLUT Points (@Configurable) ---
    public static double lutDist1 = 36.0;
    public static double lutVel1  = 1350.0;

    public static double lutDist2 = 60.0;
    public static double lutVel2  = 1500.0;

    public static double lutDist3 = 84.0;
    public static double lutVel3  = 1680.0;

    public static double lutDist4 = 108.0;
    public static double lutVel4  = 1880.0;

    private InterpLUT flywheelLUT = new InterpLUT();
    private double[] lastLutSnapshot = new double[8];

    // --- Tunable Limelight Auto-Aim & Clustering Constants (@Configurable) ---
    public static int limelightPipeline = 9;
    public static double aimkP = 0.008;
    public static double minAimPower = 0.08;
    public static double aimDeadband = 1.5;
    public static boolean invertAim = false;

    // Camera is 6 inches left of shooter centerline
    public static double cameraLeftOffsetInches = 6.0;
    public static double staticTxTrimDeg = 0.0;

    // Max angular distance (degrees) between tags to be considered the same hive cluster
    public static double clusterRadiusDeg = 8.0;
    // Set to 2 to ignore stray single tags; set to 1 to allow single-tag clusters if others are occluded
    public static int minTagsPerCluster = 1;

    // Helper class representing a cluster of AprilTags on a hive
    private static class TagCluster {
        double sumTx = 0;
        double sumTy = 0;
        double sumDistMeters = 0;
        int count = 0;

        void addTag(double tx, double ty, double distMeters) {
            sumTx += tx;
            sumTy += ty;
            sumDistMeters += distMeters;
            count++;
        }

        double getCenterTx() {
            return sumTx / count;
        }

        double getCenterTy() {
            return sumTy / count;
        }

        double getCenterDistInches() {
            return (sumDistMeters / count) * 39.3701;
        }
    }

    /**
     * Custom velocity PIDF controller outputting motor power [0.0, 1.0]
     * without using RUN_USING_ENCODER / setVelocity().
     */
    private double computeFlywheelPower(double targetVelocity, double currentVelocity) {
        double dt = pidTimer.seconds();
        pidTimer.reset();

        if (targetVelocity <= 0.0) {
            integralSum = 0.0;
            lastError = 0.0;
            lastTargetVel = 0.0;
            return 0.0;
        }

        // Reset integral when stepping between idle and shooting speeds
        if (Math.abs(targetVelocity - lastTargetVel) > 100.0) {
            integralSum = 0.0;
        }
        lastTargetVel = targetVelocity;

        double error = targetVelocity - currentVelocity;

        if (dt > 0.0 && dt < 0.25) {
            if (Math.abs(error) <= flywheelIntegralZone) {
                integralSum += error * dt;
            } else {
                integralSum = 0.0;
            }
        }

        double derivative = (dt > 0.0 && dt < 0.25) ? (error - lastError) / dt : 0.0;
        lastError = error;

        double feedForward = flywheelF * targetVelocity;
        double output = feedForward
                + (flywheelP * error)
                + (flywheelI * integralSum)
                + (flywheelD * derivative);

        // Clamp to [0.0, 1.0] so the flywheel coasts down instead of braking in reverse
        return Range.clip(output, 0.0, 1.0);
    }

    /**
     * Builds (or rebuilds) the InterpLUT from the @Configurable static fields
     * whenever any distance or velocity point is edited on the dashboard.
     */
    private void rebuildLutIfChanged() {
        double[] current = {
                lutDist1, lutVel1,
                lutDist2, lutVel2,
                lutDist3, lutVel3,
                lutDist4, lutVel4
        };

        boolean changed = false;
        for (int i = 0; i < current.length; i++) {
            if (current[i] != lastLutSnapshot[i]) {
                changed = true;
                break;
            }
        }

        if (!changed) {
            return;
        }

        // Guard against duplicate X keys while editing numbers live in the dashboard
        double d1 = lutDist1;
        double d2 = Math.max(lutDist2, d1 + 0.1);
        double d3 = Math.max(lutDist3, d2 + 0.1);
        double d4 = Math.max(lutDist4, d3 + 0.1);

        InterpLUT updatedLUT = new InterpLUT();
        updatedLUT.add(d1, lutVel1);
        updatedLUT.add(d2, lutVel2);
        updatedLUT.add(d3, lutVel3);
        updatedLUT.add(d4, lutVel4);
        updatedLUT.createLUT();

        flywheelLUT = updatedLUT;
        lastLutSnapshot = current;
    }

    /**
     * Groups visible AprilTags into spatial clusters and returns the cluster
     * with the highest average ty (highest in the camera frame).
     */
    private TagCluster findHighestCluster(List<LLResultTypes.FiducialResult> tags) {
        if (tags == null || tags.isEmpty()) {
            return null;
        }

        List<TagCluster> clusters = new ArrayList<>();

        for (LLResultTypes.FiducialResult tag : tags) {
            double tx = tag.getTargetXDegrees();
            double ty = tag.getTargetYDegrees();
            double distMeters = (tag.getTargetPoseCameraSpace() != null)
                    ? tag.getTargetPoseCameraSpace().getPosition().z
                    : 0.0;

            TagCluster matchedCluster = null;
            double closestDist = clusterRadiusDeg;

            // Find the closest existing cluster within clusterRadiusDeg
            for (TagCluster cluster : clusters) {
                double dx = tx - cluster.getCenterTx();
                double dy = ty - cluster.getCenterTy();
                double dist = Math.hypot(dx, dy);

                if (dist <= closestDist) {
                    closestDist = dist;
                    matchedCluster = cluster;
                }
            }

            if (matchedCluster != null) {
                matchedCluster.addTag(tx, ty, distMeters);
            } else {
                TagCluster newCluster = new TagCluster();
                newCluster.addTag(tx, ty, distMeters);
                clusters.add(newCluster);
            }
        }

        // Select the valid cluster with the highest ty value
        TagCluster highestCluster = null;
        double maxTy = Double.NEGATIVE_INFINITY;

        for (TagCluster cluster : clusters) {
            if (cluster.count >= minTagsPerCluster && cluster.getCenterTy() > maxTy) {
                maxTy = cluster.getCenterTy();
                highestCluster = cluster;
            }
        }

        return highestCluster;
    }

    @Override
    public void runOpMode() {
        FL = hardwareMap.get(DcMotor.class, "fL");
        BL = hardwareMap.get(DcMotor.class, "bL");
        FR = hardwareMap.get(DcMotor.class, "fR");
        BR = hardwareMap.get(DcMotor.class, "bR");
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        blocker = hardwareMap.get(Servo.class, "blocker");
        flower = hardwareMap.get(Servo.class, "flower");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(limelightPipeline);
        limelight.start();

        FR.setDirection(DcMotor.Direction.REVERSE);
        BR.setDirection(DcMotor.Direction.REVERSE);
        FL.setDirection(DcMotor.Direction.FORWARD);
        BL.setDirection(DcMotor.Direction.FORWARD);

        flywheel.setDirection(DcMotor.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Initial LUT build from @Configurable fields
        lastLutSnapshot[0] = Double.NaN;
        rebuildLutIfChanged();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();
        pidTimer.reset();

        while (opModeIsActive()) {
            // Rebuilds LUT automatically if dashboard values are edited mid-run
            rebuildLutIfChanged();

            double axial   = -gamepad2.left_stick_y;
            double lateral =  gamepad2.left_stick_x;
            double yaw     =  gamepad2.right_stick_x;

            // --- LIMELIGHT HIGHEST-CLUSTER AUTO-AIM ---
            LLResult data = limelight.getLatestResult();
            TagCluster targetCluster = null;

            if (data != null && data.isValid()) {
                List<LLResultTypes.FiducialResult> fiducials = data.getFiducialResults();
                targetCluster = findHighestCluster(fiducials);
            }

            // Update shootingSpeed from InterpLUT whenever a valid target cluster is visible
            if (targetCluster != null && targetCluster.getCenterDistInches() > 1.0) {
                shootingSpeed = (int) Math.round(flywheelLUT.get(targetCluster.getCenterDistInches()));
            }

            boolean isAiming = (gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.1);
            boolean isAligned = false;

            if (isAiming && targetCluster != null) {
                double rawTx = targetCluster.getCenterTx();
                double distInches = targetCluster.getCenterDistInches();

                double parallaxOffsetDeg = (distInches > 1.0)
                        ? Math.toDegrees(Math.atan2(cameraLeftOffsetInches, distInches))
                        : 0.0;

                double tx = -(rawTx - parallaxOffsetDeg - staticTxTrimDeg);

                if (Math.abs(tx) > aimDeadband) {
                    double turnPower = tx * aimkP;
                    turnPower += Math.copySign(minAimPower, tx);
                    yaw = invertAim ? -turnPower : turnPower;
                } else {
                    yaw = 0;
                    isAligned = true;
                }
            }

            // Mecanum kinematics
            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;

            double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }

            // INTAKE
            if (gamepad1.a || gamepad1.dpad_up || gamepad2.a || gamepad2.dpad_up || gamepad1.right_trigger > 0.1) {
                intake.setPower(1);
            } else if (gamepad1.b || gamepad1.dpad_down || gamepad2.b || gamepad2.dpad_down) {
                intake.setPower(-1);
            } else {
                intake.setPower(0);
            }

            if (gamepad1.right_bumper || gamepad2.right_bumper) {
                flower.setPosition(flowerDOWN);
            } else {
                flower.setPosition(flowerUP);
            }

            // TRANSFER
            if (gamepad1.dpad_up || gamepad2.dpad_up || gamepad1.right_trigger > 0.1) {
                transfer.setPower(1);
            } else if (gamepad1.dpad_down || gamepad2.dpad_down) {
                transfer.setPower(-1);
            } else {
                transfer.setPower(0);
            }

            // FLYWHEEL (CUSTOM PIDF + setPower) & BLOCKER
            double targetFlywheelVel = (gamepad1.right_trigger > 0.1 || gamepad2.right_trigger > 0.1)
                    ? shootingSpeed
                    : idleSpeed;
            double currentFlywheelVel = flywheel.getVelocity();
            double flywheelPower = computeFlywheelPower(targetFlywheelVel, currentFlywheelVel);
            flywheel.setPower(flywheelPower);

            if (gamepad1.left_bumper || gamepad2.left_bumper) {
                blocker.setPosition(blockerUP);
            } else {
                blocker.setPosition(blockerDOWN);
            }

            // Send power to wheels
            FL.setPower(frontLeftPower);
            FR.setPower(frontRightPower);
            BL.setPower(backLeftPower);
            BR.setPower(backRightPower);

            // Telemetry
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            if (targetCluster != null) {
                telemetry.addData("Highest Cluster", "Tags: %d | tx: %.2f | ty: %.2f | dist: %.1f in",
                        targetCluster.count, targetCluster.getCenterTx(), targetCluster.getCenterTy(), targetCluster.getCenterDistInches());
            } else {
                telemetry.addData("Highest Cluster", "None");
            }
            telemetry.addData("Auto-Aim", isAiming ? (isAligned ? "LOCKED" : "TURNING") : "OFF");
            telemetry.addData("Flywheel", "Target: %.0f | Actual: %.0f | Power: %.2f",
                    targetFlywheelVel, currentFlywheelVel, flywheelPower);
            telemetry.update();
        }

        limelight.stop();
    }
}