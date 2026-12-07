//package org.firstinspires.ftc.teamcode;
//
//import com.qualcomm.robotcore.eventloop.opmode.Disabled;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.Servo;
//import com.qualcomm.robotcore.util.ElapsedTime;
//import com.qualcomm.robotcore.util.Range;
//
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.vision.VisionPortal;
//import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
//import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//
//import java.util.List;
//import java.util.Map;
//import java.util.TreeMap;
//
//@Disabled
//@TeleOp(name = "Flycode_v2")
//public class Flycode_v2 extends LinearOpMode {
//
//    // Hardware
//    private DcMotor FL, FR, BL, BR;
//    private DcMotorEx flywheel;
//    private Servo blocker;
//    public Servo flower;
//    private DcMotor intake;
//    private DcMotor transfer;
//
//    // Vision
//    private AprilTagProcessor aprilTag;
//    private VisionPortal visionPortal;
//
//    // Lookup Table (Maps Distance in Inches -> Flywheel Velocity in Ticks/Sec)
//    private InterpLUT flywheelLUT = new InterpLUT();
//
//    // Non-blocking Shooter State Machine
//    private enum ShooterState { IDLE, SPIN_UP, FIRE, RESET }
//    private ShooterState shooterState = ShooterState.IDLE;
//    private ElapsedTime shootTimer = new ElapsedTime();
//
//    // Tuning Constants
//    private final int DESIRED_TAG_ID = 1; // Target AprilTag ID (-1 for any)
//    private final double TURN_GAIN = 0.025; // Heading P-gain
//    private final double MAX_TURN_SPEED = 0.6; // Max auto-turn power
//    private final double DEFAULT_TPS = 1600.0; // Fallback speed if no tag is visible
//    private final double VELOCITY_TOLERANCE = 50.0; // Allowable TPS error before firing
//
//    // Servo Positions
//    private final double INDEXER_REST = 0.2;
//    private final double INDEXER_PUSH = 0.8;
//
//    @Override
//    public void runOpMode() {
//// 1. Initialize Drivetrain
//        FL = hardwareMap.get(DcMotor.class, "frontLeft");
//        FR = hardwareMap.get(DcMotor.class, "frontRight");
//        BL = hardwareMap.get(DcMotor.class, "backLeft");
//        BR = hardwareMap.get(DcMotor.class, "backRight");
//
//        FL.setDirection(DcMotorSimple.Direction.REVERSE);
//        BL.setDirection(DcMotorSimple.Direction.REVERSE);
//
//        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//
//// 2. Initialize Shooter Hardware
//        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
//        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//
//        blocker = hardwareMap.get(Servo.class, "indexer");
//        blocker.setPosition(INDEXER_REST);
//
//// 3. Populate Interpolating Lookup Table (Distance in Inches -> Ticks Per Second)
//// Replace these sample points with your tested field values!
//        flywheelLUT.add(24.0, 1350.0);
//        flywheelLUT.add(48.0, 1550.0);
//        flywheelLUT.add(72.0, 1800.0);
//        flywheelLUT.add(96.0, 2100.0);
//        flywheelLUT.add(120.0, 2450.0);
//        flywheelLUT.createLUT();
//
//// 4. Initialize VisionPortal
//        initAprilTag();
//
//        telemetry.addLine("Ready. Hold Left Bumper to aim/spin up, Right Trigger to fire.");
//        telemetry.update();
//
//        waitForStart();
//
//        while (opModeIsActive()) {
//// --- A. VISION & TARGET LOOKUP ---
//            AprilTagDetection targetTag = getTargetTag(DESIRED_TAG_ID);
//            boolean tagVisible = (targetTag != null && targetTag.ftcPose != null);
//
//            double targetVelocityTPS = DEFAULT_TPS;
//            double currentDistance = -1.0;
//
//            if (tagVisible) {
//// ftcPose.range returns straight-line distance in inches (default unit)
//                currentDistance = targetTag.ftcPose.range;
//                targetVelocityTPS = flywheelLUT.get(currentDistance);
//            }
//
//// --- B. DRIVETRAIN & AUTO-AIM ---
//            double drive = -gamepad1.left_stick_y;
//            double strafe = gamepad1.left_stick_x;
//            double turn = gamepad1.right_stick_x;
//
//            if (gamepad1.left_bumper && tagVisible) {
//                double headingError = targetTag.ftcPose.bearing;
//                turn = Range.clip(-headingError * TURN_GAIN, -MAX_TURN_SPEED, MAX_TURN_SPEED);
//            }
//
//            driveMecanum(drive, strafe, turn);
//
//// --- C. NON-BLOCKING SHOOTER STATE MACHINE ---
//// Holding Left Bumper pre-spins the flywheel to the live LUT speed while aiming
//            boolean aimAndSpinHeld = gamepad1.left_bumper;
//            boolean firePressed = gamepad1.right_trigger > 0.5;
//
//            switch (shooterState) {
//                case IDLE:
//                    blocker.setPosition(INDEXER_REST);
//                    if (aimAndSpinHeld || firePressed) {
//                        shooterState = ShooterState.SPIN_UP;
//                    } else {
//                        flywheel.setVelocity(0);
//                    }
//                    break;
//
//                case SPIN_UP:
//// Continuously adjust flywheel speed as distance changes while moving
//                    flywheel.setVelocity(targetVelocityTPS);
//
//                    if (!aimAndSpinHeld && !firePressed) {
//                        shooterState = ShooterState.IDLE;
//                    } else if (firePressed && Math.abs(flywheel.getVelocity() - targetVelocityTPS) < VELOCITY_TOLERANCE) {
//                        shootTimer.reset();
//                        shooterState = ShooterState.FIRE;
//                    }
//                    break;
//
//                case FIRE:
//                    flywheel.setVelocity(targetVelocityTPS);
//                    blocker.setPosition(INDEXER_PUSH);
//
//                    if (shootTimer.milliseconds() >= 250) {
//                        shootTimer.reset();
//                        shooterState = ShooterState.RESET;
//                    }
//                    break;
//
//                case RESET:
//                    flywheel.setVelocity(targetVelocityTPS);
//                    blocker.setPosition(INDEXER_REST);
//
//                    if (shootTimer.milliseconds() >= 200) {
//// Return to SPIN_UP if driver is still holding aim/fire, else IDLE
//                        shooterState = (aimAndSpinHeld || firePressed) ? ShooterState.SPIN_UP : ShooterState.IDLE;
//                    }
//                    break;
//            }
//
//// --- D. TELEMETRY ---
//            telemetry.addData("Tag Visible", tagVisible ? "YES (ID " + targetTag.id + ")" : "NO (Using Fallback)");
//            if (tagVisible) {
//                telemetry.addData("Distance", "%.1f in", currentDistance);
//                telemetry.addData("Bearing Error", "%.1f deg", targetTag.ftcPose.bearing);
//            }
//            telemetry.addData("Shooter State", shooterState);
//            telemetry.addData("Target Vel", "%.0f TPS", targetVelocityTPS);
//            telemetry.addData("Actual Vel", "%.0f TPS", flywheel.getVelocity());
//            telemetry.update();
//        }
//
//        visionPortal.close();
//    }
//
//    private void driveMecanum(double drive, double strafe, double turn) {
//        double fl = drive + strafe + turn;
//        double fr = drive - strafe - turn;
//        double bl = drive - strafe + turn;
//        double br = drive + strafe - turn;
//
//        double max = Math.max(Math.abs(fl), Math.max(Math.abs(fr), Math.max(Math.abs(bl), Math.abs(br))));
//        if (max > 1.0) {
//            fl /= max;
//            fr /= max;
//            bl /= max;
//            br /= max;
//        }
//
//        FL.setPower(fl);
//        FR.setPower(fr);
//        BL.setPower(bl);
//        BR.setPower(br);
//    }
//
//    private void initAprilTag() {
//        aprilTag = new AprilTagProcessor.Builder().build();
//        visionPortal = new VisionPortal.Builder()
//                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
//                .addProcessor(aprilTag)
//                .build();
//    }
//
//    private AprilTagDetection getTargetTag(int desiredId) {
//        List<AprilTagDetection> detections = aprilTag.getDetections();
//        for (AprilTagDetection detection : detections) {
//            if (detection.metadata != null && (desiredId == -1 || detection.id == desiredId)) {
//                return detection;
//            }
//        }
//        return null;
//    }
//
//    /**
//     * Built-in Linear Interpolating Lookup Table (matches FTCLib InterpLUT API).
//     * If you already import com.arcrobotics.ftclib.util.InterpLUT, you can delete this inner class.
//     */
//    public static class InterpLUT {
//        private final TreeMap<Double, Double> table = new TreeMap<>();
//
//        public void add(double input, double output) {
//            table.put(input, output);
//        }
//
//        public void createLUT() {
//            if (table.size() < 2) {
//                throw new IllegalStateException("InterpLUT requires at least 2 data points.");
//            }
//        }
//
//        public double get(double input) {
//            if (table.containsKey(input)) return table.get(input);
//
//            Map.Entry<Double, Double> lower = table.floorEntry(input);
//            Map.Entry<Double, Double> upper = table.ceilingEntry(input);
//
//// Clamp to min/max table values if distance is outside calibrated range
//            if (lower == null) return upper.getValue();
//            if (upper == null) return lower.getValue();
//
//// Linear interpolation formula
//            double x0 = lower.getKey(), y0 = lower.getValue();
//            double x1 = upper.getKey(), y1 = upper.getValue();