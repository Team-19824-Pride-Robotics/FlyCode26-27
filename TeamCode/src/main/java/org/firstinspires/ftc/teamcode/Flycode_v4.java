package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.ArrayList;
import java.util.List;

@Configurable
@TeleOp(name="Fly Code", group="Linear OpMode")
public class Flycode_v4 extends LinearOpMode {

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

    // --- Tunable Limelight Auto-Aim & Clustering Constants (@Configurable) ---
    public static int limelightPipeline = 0;
    public static double aimkP = 0.025;
    public static double minAimPower = 0.08;
    public static double aimDeadband = 1.5;
    public static boolean invertAim = false;

    // Max angular distance (degrees) between tags to be considered the same hive cluster
    public static double clusterRadiusDeg = 8.0;
    // Set to 2 to ignore stray single tags; set to 1 to allow single-tag clusters if others are occluded
    public static int minTagsPerCluster = 1;

    // Helper class representing a cluster of AprilTags on a hive
    private static class TagCluster {
        double sumTx = 0;
        double sumTy = 0;
        int count = 0;

        void addTag(double tx, double ty) {
            sumTx += tx;
            sumTy += ty;
            count++;
        }

        double getCenterTx() {
            return sumTx / count;
        }

        double getCenterTy() {
            return sumTy / count;
        }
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
                matchedCluster.addTag(tx, ty);
            } else {
                TagCluster newCluster = new TagCluster();
                newCluster.addTag(tx, ty);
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
        flywheel = hardwareMap.get(DcMotorEx.class, "launch");
        blocker = hardwareMap.get(Servo.class, "blocker");
        flower = hardwareMap.get(Servo.class, "flower1");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(limelightPipeline);
        limelight.start();

        FR.setDirection(DcMotor.Direction.REVERSE);
        BR.setDirection(DcMotor.Direction.REVERSE);
        FL.setDirection(DcMotor.Direction.FORWARD);
        BL.setDirection(DcMotor.Direction.FORWARD);

        flywheel.setDirection(DcMotor.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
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

            boolean isAiming = (gamepad1.left_trigger > 0.1 || gamepad2.left_trigger > 0.1);
            boolean isAligned = false;

            if (isAiming && targetCluster != null) {
                double tx = targetCluster.getCenterTx();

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
            if (gamepad1.a || gamepad1.dpad_up || gamepad2.a || gamepad2.dpad_up) {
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
            if (gamepad1.dpad_up || gamepad2.dpad_up) {
                transfer.setPower(1);
            } else if (gamepad1.dpad_down || gamepad2.dpad_down) {
                transfer.setPower(-1);
            } else {
                transfer.setPower(0);
            }

            // FLYWHEEL & BLOCKER
            if (gamepad1.right_trigger > 0.1 || gamepad2.right_trigger > 0.1) {
                flywheel.setVelocity(shootingSpeed);
            } else {
                flywheel.setVelocity(idleSpeed);
            }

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
                telemetry.addData("Highest Cluster", "Tags: %d | tx: %.2f | ty: %.2f",
                        targetCluster.count, targetCluster.getCenterTx(), targetCluster.getCenterTy());
            } else {
                telemetry.addData("Highest Cluster", "None");
            }
            telemetry.addData("Auto-Aim", isAiming ? (isAligned ? "LOCKED" : "TURNING") : "OFF");
            telemetry.addData("Flywheel Vel", "%.0f", flywheel.getVelocity());
            telemetry.update();
        }

        limelight.stop();
    }
}