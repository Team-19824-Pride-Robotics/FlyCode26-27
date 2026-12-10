

package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;


@Configurable
@TeleOp(name="Fly Code", group="Linear OpMode")

public class Flycode extends LinearOpMode {

    // Declare OpMode members for each of the 4 motors.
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

   public static double blockerUP = 0.5;
   public static double blockerDOWN = 0.36;
    public static double flowerUP = 0.74;
    public static double flowerDOWN = 0.20;

    public static int shootingSpeed = 1500;
    public static int idleSpeed = 750;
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
       // limelight = hardwareMap.get(Limelight3A.class, "limelight");
       // limelight.pipelineSwitch(0);
       // limelight.start();
       // pollenFly.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
       // pollenFly.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        // nectarFly.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        //nectarFly.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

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
        FR.setDirection(DcMotor.Direction.REVERSE);
        BR.setDirection(DcMotor.Direction.REVERSE);
        flywheel.setDirection(DcMotor.Direction.REVERSE);
        FL.setDirection(DcMotor.Direction.FORWARD);
        BL.setDirection(DcMotor.Direction.FORWARD);

        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            double max;

            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double axial   = -gamepad2.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral =  gamepad2.left_stick_x;
            double yaw     =  gamepad2.right_stick_x;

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
            if(gamepad1.a||gamepad1.dpad_up || gamepad2.a || gamepad2.dpad_up){
                intake.setPower(1);
            } else if(gamepad1.b||gamepad1.dpad_down|| gamepad2.b || gamepad2.dpad_down){
                intake.setPower(-1);
            }else{
                intake.setPower(0);
            }

            if (gamepad1.right_bumper||gamepad2.right_bumper){
                flower.setPosition(flowerDOWN);
            }
            else {
                flower.setPosition(flowerUP);
            }
            //  TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER TRANSFER
            if(gamepad1.dpad_up || gamepad2.dpad_up){
                transfer.setPower(1);
            } else if(gamepad1.dpad_down || gamepad2.dpad_down){
                transfer.setPower(-1);
            }else{
                transfer.setPower(0);
            }


//  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL  FLYWHEEL
            if (gamepad1.right_trigger > .1 || gamepad2.right_trigger > .1) {
               flywheel.setVelocity(shootingSpeed);
            } else {
                flywheel.setVelocity(idleSpeed);
            }
            if (gamepad1.left_bumper || gamepad2.left_bumper) {
                blocker.setPosition(blockerUP);
            } else {
                blocker.setPosition(blockerDOWN);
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
//            flywheel.setVelocity(idleSpeed);

            // Show the elapsed game time and wheel power.
            telemetry.addData("Status", "Run Time: " + runtime.toString());


            telemetry.update();
        }
    }}
