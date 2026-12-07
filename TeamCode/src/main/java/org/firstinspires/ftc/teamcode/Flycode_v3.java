package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.arcrobotics.ftclib.util.InterpLUT;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

// @Config exposes all 'public static' (non-final) fields to the FTC Dashboard web interface
@Config
@TeleOp(name = "Flycode_v3", group = "Competition")
public class Flycode_v3 extends LinearOpMode {

    // =========================================================================
    // 1. LIVE-TUNABLE CONSTANTS (Adjustable in FTC Dashboard)
    // =========================================================================

    // Custom Flywheel PIDF Gains
    public static double kP = 0.0025; // Proportional: reacts to current speed error
    public static double kI = 0.0;    // Integral: usually 0 for flywheels
    public static double kD = 0.0001; // Derivative: dampens speed overshoot
    public static double kF = 0.00035;// Feedforward: baseline power for target velocity (1.0 / maxTicksPerSec)

    // Drivetrain Auto-Aim Heading PID Gains
    public static double turnKP = 0.025;
    public static double turnKI = 0.0;
    public static double turnKD = 0.0015;

    // Firing Tolerances & Idle Speed
    public static double VELOCITY_TOLERANCE  = 50.0;   // Acceptable flywheel error (ticks/sec) before feeding
    public static double AIM_TOLERANCE_DEG   = 2.0;    // Acceptable aiming error (degrees) before feeding
    public static double IDLE_FLYWHEEL_SPEED = 1400.0; // Baseline speed (ticks/sec) when continuous spin is ON

    // Lookup Table Points: Distance (meters), Flywheel Speed (ticks/sec), Time of Flight (seconds)
    public static double DIST_1 = 1.0, SPEED_1 = 1450.0, TOF_1 = 0.35;
    public static double DIST_2 = 1.5, SPEED_2 = 1620.0, TOF_2 = 0.48;
    public static double DIST_3 = 2.0, SPEED_3 = 1800.0, TOF_3 = 0.62;
    public static double DIST_4 = 2.5, SPEED_4 = 2050.0, TOF_4 = 0.78;
    public static double DIST_5 = 3.0, SPEED_5 = 2350.0, TOF_5 = 0.95;

    // =========================================================================
    // 2. FIXED PHYSICAL ROBOT MEASUREMENTS
    // =========================================================================
    private static final double LIMELIGHT_MOUNT_ANGLE_DEG = 25.0; // Camera tilt angle above horizontal
    private static final double LIMELIGHT_LENS_HEIGHT_M   = 0.30; // Height of camera lens from floor (meters)
    private static final double TARGET_HEIGHT_M           = 1.05; // Height of target/AprilTag center (meters)

    // =========================================================================
    // 3. HARDWARE & CONTROL OBJECTS
    // =========================================================================
    private DcMotorEx frontRight, frontLeft, backRight, backLeft;
    private DcMotorEx flywheel;
    private DcMotor intake, transfer;

    private Limelight3A limelight;
    private GoBildaPinpointDriver pinpoint;

    private InterpLUT flywheelSpeedLUT = new InterpLUT();
    private InterpLUT timeOfFlightLUT  = new InterpLUT();
    private double lastLutChecksum     = 0.0; // Tracks live Dashboard edits to LUT numbers

    private PIDFController flywheelPIDF = new PIDFController(kP, kI, kD, kF);
    private PIDController headingPID    = new PIDController(turnKP, turnKI, turnKD);

    // =========================================================================
    // 4. STATE TRACKERS (Edge Detection)
    // =========================================================================
    private boolean continuousFlywheelEnabled = true;  // Starts ON when match begins
    private boolean lastFlywheelTogglePressed = false; // Prevents flickering when holding gamepad2.y
    private boolean wasReadyToFire            = false; // Triggers gamepad rumble once per lock-on

    @Override
    public void runOpMode() throws InterruptedException {
        // Stream telemetry and live graphs to BOTH Driver Station and FTC Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        initHardware();
        rebuildLookupTablesIfNeeded();

        telemetry.addData("Status", "Initialized. Dashboard: http://192.168.43.1:8080/dash");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // 1. Sync any live tuning changes from FTC Dashboard
            syncDashboardTuning();

            // 2. Poll odometry and vision sensors
            pinpoint.update();
            LLResult llResult = limelight.getLatestResult();

            // 3. Edge-detected toggle on Gamepad 2 (Y button) for continuous flywheel spin
            boolean currentTogglePressed = gamepad2.y;
            if (currentTogglePressed && !lastFlywheelTogglePressed) {
                continuousFlywheelEnabled = !continuousFlywheelEnabled;
            }
            lastFlywheelTogglePressed = currentTogglePressed;

            // 4. Check if either driver is holding the shoot trigger
            boolean isShooting = (gamepad1.right_trigger > 0.1 || gamepad2.right_trigger > 0.1);

            // 5. Run shoot-on-the-move math, flywheel PIDF, auto-aim, and rumble feedback
            double autoTurnPower = executeShootOnTheMove(llResult, isShooting, continuousFlywheelEnabled);

            if (!isShooting) {
                headingPID.reset(); // Clear accumulated heading error when not actively aiming
            }

            // 6. Drive Mecanum (autoTurnPower overrides manual turning during a shot)
            driveRobotCentric(isShooting, autoTurnPower);

            // 7. Handle manual intake and outtake/unjam controls
            handleIntakeAndTransfer(isShooting);

            // 8. Push telemetry updates
            telemetry.addData("ContinuousFlywheel", continuousFlywheelEnabled ? "ON" : "OFF");
            telemetry.update();
        }

        // Cleanly stop camera processing when OpMode stops
        limelight.stop();
    }

    /**
     * Initializes motors, sensors, directions, and zero-power behaviors.
     */
    private void initHardware() {
        frontRight = hardwareMap.get(DcMotorEx.class, "FR");
        frontLeft  = hardwareMap.get(DcMotorEx.class, "FL");
        backRight  = hardwareMap.get(DcMotorEx.class, "BR");
        backLeft   = hardwareMap.get(DcMotorEx.class, "BL");

        // Reverse left motors so positive power drives forward
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        // Brake drivetrain motors for crisp stopping
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Flywheel uses RUN_WITHOUT_ENCODER because we run our own custom PIDF loop
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // Float protects gears/belts on coast-down

        intake   = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        // Start Limelight 3A on pipeline 0
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();

        // Initialize goBILDA Pinpoint Odometry Computer
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(0.1859736067103589, 3.405213243379368, DistanceUnit.MM); // Replace with your pod offsets from robot center (mm)
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        pinpoint.resetPosAndIMU();
    }

    /**
     * Pushes live FTC Dashboard values into PID controllers and rebuilds LUTs if edited.
     */
    private void syncDashboardTuning() {
        flywheelPIDF.setPIDF(kP, kI, kD, kF);
        headingPID.setPID(turnKP, turnKI, turnKD);
        rebuildLookupTablesIfNeeded();
    }

    /**
     * Reconstructs the InterpLUT tables only when one of the Dashboard DIST/SPEED/TOF values changes.
     */
    private void rebuildLookupTablesIfNeeded() {
        double currentChecksum = DIST_1 + SPEED_1 + TOF_1
                + DIST_2 + SPEED_2 + TOF_2
                + DIST_3 + SPEED_3 + TOF_3
                + DIST_4 + SPEED_4 + TOF_4
                + DIST_5 + SPEED_5 + TOF_5;

        if (currentChecksum != lastLutChecksum) {
            InterpLUT newSpeedLUT = new InterpLUT();
            newSpeedLUT.add(DIST_1, SPEED_1);
            newSpeedLUT.add(DIST_2, SPEED_2);
            newSpeedLUT.add(DIST_3, SPEED_3);
            newSpeedLUT.add(DIST_4, SPEED_4);
            newSpeedLUT.add(DIST_5, SPEED_5);
            newSpeedLUT.createLUT();

            InterpLUT newTofLUT = new InterpLUT();
            newTofLUT.add(DIST_1, TOF_1);
            newTofLUT.add(DIST_2, TOF_2);
            newTofLUT.add(DIST_3, TOF_3);
            newTofLUT.add(DIST_4, TOF_4);
            newTofLUT.add(DIST_5, TOF_5);
            newTofLUT.createLUT();

            flywheelSpeedLUT = newSpeedLUT;
            timeOfFlightLUT  = newTofLUT;
            lastLutChecksum  = currentChecksum;
        }
    }

    /**
     * Field-Centric Mecanum Drive with Auto-Aim Heading Override.
     */
    private void driveFieldCentric(boolean autoAimActive, double autoTurnPower) {
        double y = -gamepad1.left_stick_y;
        double x =  gamepad1.left_stick_x * 1.1;

        // Use auto-aim rotation while shooting unless the driver manually overrides with right stick
        double rx;
        if (autoAimActive && Math.abs(gamepad1.right_stick_x) < 0.1) {
            rx = autoTurnPower;
        } else {
            rx = gamepad1.right_stick_x;
        }

        // Reset field-centric forward direction mid-match if needed
        if (gamepad1.options) {
            pinpoint.resetPosAndIMU();
        }

        double botHeading = pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1.0);
        frontLeft.setPower((rotY + rotX + rx) / denominator);
        backLeft.setPower((rotY - rotX + rx) / denominator);
        frontRight.setPower((rotY - rotX - rx) / denominator);
        backRight.setPower((rotY + rotX - rx) / denominator);
    }

    /**
     * Robot-Centric Mecanum Drive with Auto-Aim Heading Override.
     */
    private void driveRobotCentric(boolean autoAimActive, double autoTurnPower) {
        double y = -gamepad1.left_stick_y;
        double x =  gamepad1.left_stick_x * 1.1;

        // Use auto-aim rotation while shooting unless the driver manually overrides with right stick
        double rx;
        if (autoAimActive && Math.abs(gamepad1.right_stick_x) < 0.1) {
            rx = autoTurnPower;
        } else {
            rx = gamepad1.right_stick_x;
        }

        // Optional: keep IMU/odometry reset if you still want a quick reset button for Pinpoint
        if (gamepad1.options) {
            pinpoint.resetPosAndIMU();
        }

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        frontLeft.setPower((y + x + rx) / denominator);
        backLeft.setPower((y - x + rx) / denominator);
        frontRight.setPower((y - x - rx) / denominator);
        backRight.setPower((y + x - rx) / denominator);
    }

    /**
     * Controls intake and manual reverse/unjam actions.
     */
    private void handleIntakeAndTransfer(boolean isShooting) {
        if (gamepad1.left_bumper || gamepad2.left_bumper) {
            intake.setPower(1.0);
        } else if (gamepad1.left_trigger > 0.1) {
            intake.setPower(-1.0);
            transfer.setPower(-1.0);
        } else {
            intake.setPower(0.0);
            if (!isShooting) {
                transfer.setPower(0.0);
            }
        }
    }

    /**
     * Handles 2D shoot-on-the-move distance/lead compensation, custom flywheel PIDF,
     * auto-aim heading calculation, transfer feed gating, and controller rumble alerts.
     */
    private double executeShootOnTheMove(LLResult llResult, boolean isShooting, boolean continuousSpin) {
        double rawDistance = 1.5;
        double tx = 0.0;
        boolean hasTarget = (llResult != null && llResult.isValid());

        // 1. CALCULATE STATIC DISTANCE & HORIZONTAL ANGLE FROM LIMELIGHT
        if (hasTarget) {
            double ty = llResult.getTy();
            tx = llResult.getTx();

            double angleToGoalRad = Math.toRadians(LIMELIGHT_MOUNT_ANGLE_DEG + ty);
            if (Math.abs(angleToGoalRad) > 0.01) {
                rawDistance = (TARGET_HEIGHT_M - LIMELIGHT_LENS_HEIGHT_M) / Math.tan(angleToGoalRad);
            }
        }

        // 2. GET FIELD VELOCITY FROM PINPOINT (mm/s -> m/s) & ROTATE TO ROBOT FRAME
        double vxField = pinpoint.getVelX(DistanceUnit.METER);
        double vyField = pinpoint.getVelY(DistanceUnit.METER);
        double headingRad = pinpoint.getPosition().getHeading(AngleUnit.RADIANS);

        double vForward =  vxField * Math.cos(headingRad) + vyField * Math.sin(headingRad);
        double vStrafe  = -vxField * Math.sin(headingRad) + vyField * Math.cos(headingRad);

        // 3. VIRTUAL TARGET COMPENSATION (FORWARD DISTANCE + SIDEWAYS STRAFE LEAD)
        double flightTime = timeOfFlightLUT.get(rawDistance);

        double minDist = Math.min(DIST_1, DIST_5);
        double maxDist = Math.max(DIST_1, DIST_5);
        double effectiveDistance = Math.max(minDist, Math.min(maxDist, rawDistance - (vForward * flightTime)));

        double lateralDriftMeters = vStrafe * flightTime;
        double leadAngleDeg = Math.toDegrees(Math.atan2(lateralDriftMeters, rawDistance));

        // 4. CALCULATE AUTO-AIM HEADING POWER
        double turnPower = 0.0;
        double aimErrorDeg = 0.0;

        if (hasTarget) {
            aimErrorDeg = tx - leadAngleDeg;
            turnPower = Math.max(-0.6, Math.min(0.6, headingPID.calculate(aimErrorDeg, 0.0)));
        }

        // 5. RUN CUSTOM FLYWHEEL PIDF (ACTIVE IF SHOOTING OR CONTINUOUS SPIN IS ON)
        double targetVelocity = hasTarget ? flywheelSpeedLUT.get(effectiveDistance) : IDLE_FLYWHEEL_SPEED;
        double currentVelocity = flywheel.getVelocity();

        if (isShooting || continuousSpin) {
            double pidOutput = flywheelPIDF.calculate(currentVelocity, targetVelocity);
            double feedforward = targetVelocity * kF;
            double motorPower = Math.max(0.0, Math.min(1.0, pidOutput + feedforward));
            flywheel.setPower(motorPower);
        } else {
            flywheel.setPower(0.0);
            flywheelPIDF.reset();
        }

        // 6. DUAL-CONDITION FIRE GATE + EDGE-TRIGGERED CONTROLLER RUMBLE
        boolean isAtSpeed     = Math.abs(targetVelocity - currentVelocity) < VELOCITY_TOLERANCE;
        boolean isAimed       = hasTarget && (Math.abs(aimErrorDeg) < AIM_TOLERANCE_DEG);
        boolean isReadyToFire = isAtSpeed && isAimed;

        if (isReadyToFire && !wasReadyToFire) {
            gamepad1.rumble(0.8, 0.8, 200);
            gamepad2.rumble(0.8, 0.8, 200);
        } else if (!isReadyToFire && wasReadyToFire) {
            gamepad1.stopRumble();
            gamepad2.stopRumble();
        }
        wasReadyToFire = isReadyToFire;

        if (isShooting && isReadyToFire) {
            transfer.setPower(1.0);
        } else if (isShooting) {
            transfer.setPower(0.0);
        }

        // 7. TELEMETRY & FTC DASHBOARD GRAPHING VALUES
        telemetry.addData("TargetVelocity", targetVelocity);
        telemetry.addData("ActualVelocity", currentVelocity);
        telemetry.addData("AimErrorDeg", aimErrorDeg);
        telemetry.addData("LeadAngleDeg", leadAngleDeg);
        telemetry.addData("RawDistanceM", rawDistance);
        telemetry.addData("EffectiveDistanceM", effectiveDistance);
        telemetry.addData("ReadyToFire", isReadyToFire);

        return turnPower;
    }
}