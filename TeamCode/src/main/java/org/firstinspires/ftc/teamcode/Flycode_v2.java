

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.List;



@TeleOp(name="FlyCode_v2", group="Linear OpMode")

public class Flycode_v2 extends LinearOpMode {


    public static double AIM_kP        = 0.020;  // turn power per degree of error. Start here.
    public static double AIM_kD        = 0.0015; // damping, helps stop overshoot. Raise if it oscillates.
    public static double AIM_kS        = 0.07;   // minimum power to actually move the robot (static friction)
    public static double AIM_MAX_POWER = 0.50;   // cap so it never whips around
    public static double AIM_DEADBAND  = 1.0;    // degrees. Inside this we stop turning (prevents jitter)
    public static double AIM_TX_OFFSET = 0.0;    // degrees. If your shooter isn't under the camera, trim here
    public static double MAX_STALE_MS  = 100;    // ignore Limelight data older than this
    public static int    TARGET_TAG_ID = -1;     // -1 = use any valid result. Otherwise only aim at this AprilTag ID.
    public static int    LIMELIGHT_PIPELINE = 0; // the pipeline you set up for your target in the Limelight web UI

    // Declare OpMode members for each of the 4 motors.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor FL, BL, FR, BR;
    private DcMotor intake, transfer;
    private DcMotorEx flywheel;
    public Servo blocker, flower;

    //private DcMotorEx nectarFly;

    //private DcMotorEx pollenFly;

    private Limelight3A limelight;

    private double lastError = 0.0;
    private double lastDerivative = 0.0;
    private double lastFrameTimestamp = -1;
    private final ElapsedTime aimTimer = new ElapsedTime();
    private boolean wasAimed = false;



    public static int shootingSpeed = 1500;
    public static int offSpeed = 0;
    @Override
    public void runOpMode() {

        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.
        FL = hardwareMap.get(DcMotor.class, "fL");
        BL = hardwareMap.get(DcMotor.class, "bL");
        FR = hardwareMap.get(DcMotor.class, "fR");
        BR = hardwareMap.get(DcMotor.class, "bR");
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        flywheel = hardwareMap.get(DcMotorEx.class, "launch");
        blocker = hardwareMap.get(Servo.class, "blocker");
        flower = hardwareMap.get(Servo.class, "flower1");

        // pollenFly = hardwareMap.get(DcMotorEx.class, "pollenFly");
        // nectarFly = hardwareMap.get(DcMotorEx.class, "nectarFly");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.start();


        // ########################################################################################
        // !!!            IMPORTANT Drive Information. Test your motor directions.            !!!!!
        // ########################################################################################
        // Most robots need the motors on one side to be reversed to drive forward.
        // The motor reversals shown here are for a "direct drive" robot (the wheels turn the same direction as the motor shaft)
        // If your robot has additional gear reductions or uses a right-angled drive, it's important to ensure
        // that your motors are turning in the correct direction.  So, start out with the reversals here, BUT
        // when you first test your robot, push the left joystick forward and observe the direction the wheels turn.
        // Reverse the direction (flip FORWARD <-> REVERSE ) of any wheel that runs backward
        // Keep testing until ALL the wheels move the robot forward when you push the left joystick forward.
        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);
        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.FORWARD);

        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();
        aimTimer.reset();

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            double max;

            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial   = -gamepad2.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral =  gamepad2.left_stick_x;
            double yaw     =  gamepad2.right_stick_x;

            boolean aimHeld = gamepad2.left_trigger > 0.3;
            boolean driverOverriding = Math.abs(gamepad2.right_stick_x) > 0.1;

            if (aimHeld && !driverOverriding) {
                yaw = calculateAimPower();
            } else {
                resetAimController();
            }

            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            double frontLeftPower  = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower   = axial - lateral + yaw;
            double backRightPower  = axial + lateral - yaw;

            // Normalize the values so no wheel power exceeds 100%
            // This ensures that the robot maintains the desired motion.
            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }


//  INTAKE  INTAKE  INTAKE  INTAKE  INTAKE  INTAKE  INTAKE  INTAKE  INTAKE  INTAKE  INTAKE  INTAKE  INTAKE  INTAKE
            if(gamepad1.a||gamepad1.dpad_down){
                intake.setPower(1);
            } else if(gamepad1.b||gamepad1.dpad_up){
                intake.setPower(-1);
            }else{
                intake.setPower(0);
            }

            if (gamepad1.right_bumper){
                flower.setPosition(0);
            }
            else {
                flower.setPosition(0.6);
            }
            //  TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER
            if(gamepad1.dpad_up){
                transfer.setPower(1);
            } else if(gamepad1.dpad_down){
                transfer.setPower(-1);
            }else{
                transfer.setPower(0);
            }


//  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL
            if (gamepad1.right_trigger > .1) {
                flywheel.setVelocity(shootingSpeed);
            } else {
                flywheel.setVelocity(offSpeed);
            }
            if (gamepad1.left_bumper) {
                blocker.setPosition(0.34);
            } else {
                blocker.setPosition(0.5);
            }
//  LIMELIGHT  LIMELIGHT  LIMELIGHT  LIMELIGHT  LIMELIGHT  LIMELIGHT  LIMELIGHT  LIMELIGHT  LIMELIGHT  LIMELIGHT
//
//            LLResult data = limelight.getLatestResult();
//            if (data != null && data.isValid()) {
//                double tx = data.getTx(); // Horizontal offset from target
//                double ty = data.getTy(); // Vertical offset from target
//                telemetry.addData("Target X", tx);
//                telemetry.addData("Target Y", ty);
//            } else {
//                telemetry.addData("Target", "No valid target");
//            }
//
//
//
//            // Send calculated power to wheels
            FL.setPower(frontLeftPower);
            FR.setPower(frontRightPower);
            BL.setPower(backLeftPower);
            BR.setPower(backRightPower);

            // Show the elapsed game time and wheel power.
            telemetry.addData("Status", "Run Time: " + runtime.toString());


            telemetry.update();
        }
        limelight.stop();

    }

    /**
     * Returns a turn power (-AIM_MAX_POWER..+AIM_MAX_POWER) that rotates the robot toward the target.
     * Returns 0 if there is no fresh, valid target.
     *
     * Limelight tx is POSITIVE when the target is to the RIGHT of the crosshair.
     * Positive yaw turns the robot clockwise (right), so turn = +kP * error.
     * If your robot turns AWAY from the target, flip the sign where marked below.
     */
    private double calculateAimPower() {
        LLResult result = limelight.getLatestResult();

        // Reject missing, invalid, or old data
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALE_MS) {
            telemetry.addData("Target", "NONE");
            wasAimed = false;
            return 0.0;
        }

        // Pick the horizontal angle to the target
        double tx;
        if (TARGET_TAG_ID >= 0) {
            Double found = null;
            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            for (LLResultTypes.FiducialResult tag : tags) {
                if (tag.getFiducialId() == TARGET_TAG_ID) {
                    found = tag.getTargetXDegrees();
                    break;
                }
            }
            if (found == null) {
                telemetry.addData("Target", "tag " + TARGET_TAG_ID + " not seen");
                wasAimed = false;
                return 0.0;
            }
            tx = found;
        } else {
            tx = result.getTx();
        }

        double error = tx - AIM_TX_OFFSET;

        // Only recompute the derivative when the camera delivers a NEW frame
        double frameTime = result.getTimestamp();
        if (frameTime != lastFrameTimestamp) {
            double dt = aimTimer.seconds();
            aimTimer.reset();
            if (dt > 0.001 && dt < 0.5) {
                lastDerivative = (error - lastError) / dt;
            } else {
                lastDerivative = 0.0;
            }
            lastError = error;
            lastFrameTimestamp = frameTime;
        }

        boolean aimed = Math.abs(error) <= AIM_DEADBAND;

        // Rumble once when we lock on
        if (aimed && !wasAimed) {
            gamepad2.rumble(0.6, 0.6, 150);
        }
        wasAimed = aimed;

        telemetry.addData("Target", "tx=%.2f  error=%.2f  %s", tx, error, aimed ? "LOCKED" : "aiming");

        if (aimed) {
            return 0.0;
        }

        double turn = AIM_kP * error + AIM_kD * lastDerivative;   // <-- flip sign here if needed
        turn += Math.signum(error) * AIM_kS;                      // minimum "kick" to overcome friction

        return Math.max(-AIM_MAX_POWER, Math.min(AIM_MAX_POWER, turn));
    }

    private void resetAimController() {
        lastError = 0.0;
        lastDerivative = 0.0;
        lastFrameTimestamp = -1;
        wasAimed = false;
        aimTimer.reset();
    }
}
