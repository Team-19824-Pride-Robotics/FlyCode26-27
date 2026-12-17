package org.firstinspires.ftc.teamcode.autos;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.Command;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;

@Configurable
@Autonomous
public class autoFour extends OpMode {

    private Follower follower;
    private Servo flower;
    private DcMotor intake;
    private DcMotor transfer;
    private DcMotorEx flywheel;
    public Servo blocker;

    public static double FLOWER_UP = 0.78;
    public static double FLOWER_DOWN = 0.278;
//    public static double FLOWER_MID = 0.4;
    public static double blockerUP = 0.8;
    public static double blockerDOWN = 0.63;
    public static long intakeTime1 = 1000;
    public static long intakeTime2 = 1000;
    public static long flowerWait = 500;

    public static long launchTime1 = 300;
    public static long intakeBackTime = 150;
    public static long launchTime2 = 1000;

    public static long spinupTime = 2000;
    public static double targetFlywheelVel = 1540.0;
    public static double velTolerance = 50.0;
    public static double intakeX1 = 15;
    public static double intakeY2 = 120;



    // --- Custom Flywheel PIDF Gains for setPower() (@Configurable) ---


    // up P if 4th one misses
    public static double flywheelP = 0.003;
    public static double flywheelI = 0.0;
    public static double flywheelD = 0.0;
    public static double flywheelF = 0.00042;
    public static double flywheelIntegralZone = 250.0;

    private final ElapsedTime pidTimer = new ElapsedTime();
    private double desiredFlywheelVel = 0.0;
    private double integralSum = 0.0;
    private double lastError = 0.0;
    private double lastTargetVel = 0.0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(56, 8, 270);
    private final Pose scorepreloadsPose = poseFactory.of(56, 14, 270);
    private final Pose lineupCornerPose = poseFactory.of(9, 20, 270);
    private final Pose intakeCornerPose = poseFactory.of(9, 12.5, 270);
    private final Pose cornerBackupPose = poseFactory.of(20, 20, 270);
    private final Pose scoreToLineupPose = poseFactory.of(34, 115, 180);
    private final Pose lineupFlower1Pose = poseFactory.of(34, 41, 180);
    private final Pose intakeFlower1Pose = poseFactory.of(intakeX1, 41, 180);
    private final Pose flowerShakePose1 = poseFactory.of(17, 41, 180);
    private final Pose backupPose = poseFactory.of(20, 41, 90);
    private final Pose scoreFlower1Pose = poseFactory.of(38 ,115, 115);
    private final Pose intakeFlower2Pose = poseFactory.of(45, intakeY2, 90);
    private final Pose flowerShakePose2 = poseFactory.of(45, 117, 90);
    private final Pose scoreFlower2Pose = poseFactory.of(43.6831, 115.2563, 105);
    private final Pose parkingPose = poseFactory.of(9.6469, 120.6034, 0);

    private Path scorepreloads() {
        return Paths.line(startPose, scorepreloadsPose).linear(startPose, scorepreloadsPose);
    }
    private Path lineupCorner() {
        return Paths.line(scorepreloadsPose, lineupCornerPose).linear(scorepreloadsPose, lineupCornerPose);
    }

    private Path intakeCorner() {
        return Paths.line(lineupCornerPose, intakeCornerPose).linear(lineupCornerPose, intakeCornerPose);
    }

    private Path cornerToBackupHalfway() {
        return Paths.line(intakeCornerPose, cornerBackupPose).linear(intakeCornerPose, cornerBackupPose);
//                .with(Constants.foresightConfig.maxDecelerationScale.at(0.2),
//                        (Constants.foresightConfig.maxPathSpeed.at(0.2)),
//                        (Constants.foresightConfig.brakeAtEnd.at(false)));
    }
    private Path cornerToBackup() {
        return Paths.line(cornerBackupPose, backupPose).linear(cornerBackupPose, backupPose)
                .with(Constants.foresightConfig.maxDecelerationScale.at(0.25),
                        (Constants.foresightConfig.maxPathSpeed.at(0.75)));
    }

    private Path lineupFlower1() {
        return Paths.line(scoreToLineupPose, lineupFlower1Pose).linear(scoreToLineupPose, lineupFlower1Pose);
    }

    private Path scoreToLineup() {
        return Paths.line(scoreFlower1Pose, scoreToLineupPose).linear(scoreFlower1Pose, scoreToLineupPose);
    }

    private Path intakeflower1() {
        return Paths.line(lineupFlower1Pose, intakeFlower1Pose).constant(intakeFlower1Pose);
    }
    private Path flowerShakeForward1() {
        return Paths.line(intakeFlower1Pose, flowerShakePose1).constant(intakeFlower1Pose);
    }
    private Path flowerShakeBack1() {
        return Paths.line(flowerShakePose1, intakeFlower1Pose).constant(intakeFlower1Pose);
    }


    private Path backup() {
        return Paths.line(intakeFlower1Pose, backupPose).constant(backupPose);
    }

    private Path scoreflower1() {
        return Paths.line(backupPose, scoreFlower1Pose).linear(backupPose, scoreFlower1Pose);
    }

    private Path intakeflower2() {
        return Paths.line(scoreFlower1Pose, intakeFlower2Pose).linear(scoreFlower1Pose, intakeFlower2Pose);
    }
    private Path flowerShakeForward2() {
        return Paths.line(intakeFlower2Pose, flowerShakePose2).constant(intakeFlower2Pose);
    }
    private Path flowerShakeBack2() {
        return Paths.line(flowerShakePose2, intakeFlower2Pose).constant(intakeFlower2Pose);
    }
    private Path scoreflower2() {
        return Paths.line(intakeFlower2Pose, scoreFlower2Pose).linear(intakeFlower2Pose, scoreFlower2Pose);
    }

    private Path park() {
        return Paths.line(scoreFlower2Pose, parkingPose).linear(scoreFlower2Pose, parkingPose);
    }

    private boolean isFlywheelAtSpeed() {
        return flywheel.getVelocity() >= (desiredFlywheelVel - velTolerance);
    }

    /**
     * Updates the custom PIDF velocity controller and applies motor power via setPower().
     * Called every cycle in loop().
     */
    private double updateFlywheelPidf() {
        double dt = pidTimer.seconds();
        pidTimer.reset();

        if (desiredFlywheelVel <= 0.0) {
            integralSum = 0.0;
            lastError = 0.0;
            lastTargetVel = 0.0;
            flywheel.setPower(0.0);
            return 0.0;
        }

        if (Math.abs(desiredFlywheelVel - lastTargetVel) > 100.0) {
            integralSum = 0.0;
        }
        lastTargetVel = desiredFlywheelVel;

        double currentVelocity = flywheel.getVelocity();
        double error = desiredFlywheelVel - currentVelocity;

        if (dt > 0.0 && dt < 0.25) {
            if (Math.abs(error) <= flywheelIntegralZone) {
                integralSum += error * dt;
            } else {
                integralSum = 0.0;
            }
        }

        double derivative = (dt > 0.0 && dt < 0.25) ? (error - lastError) / dt : 0.0;
        lastError = error;

        double feedForward = flywheelF * desiredFlywheelVel;
        double output = feedForward
                + (flywheelP * error)
                + (flywheelI * integralSum)
                + (flywheelD * derivative);

        double power = Range.clip(output, 0.0, 1.0);
        flywheel.setPower(power);
        return power;
    }

    private Command autoRoutine() {
        return sequential(
                // move up to the first scoring position while starting the flywheel, intake, and transfer
                parallel(
                        follow(follower, scorepreloads()),
                        instant(() -> desiredFlywheelVel = targetFlywheelVel),
                        instant(() -> intake.setPower(0.6)),
                        instant(() -> transfer.setPower(1))
                ),

                // wait for the flywheel to get up to speed before launching (with a timeout just in case)
                race(
                        waitUntil(this::isFlywheelAtSpeed),
                        waitMs(spinupTime)
                ),

                // move the blocker up to launch the pollen, wait until it's finished launching before moving
                instant(() -> blocker.setPosition(blockerUP)),

                waitMs(launchTime1),
                instant(() -> intake.setPower(0)),
                waitMs(intakeBackTime),
                instant(() -> intake.setPower(0.6)),
                waitMs(launchTime2),


                instant(() -> intake.setPower(0)),
                instant(() -> transfer.setPower(0)),
                instant(() -> blocker.setPosition(blockerDOWN)),


                parallel(
                        follow(follower, lineupCorner()),
                        instant(() -> intake.setPower(0.6)),
                        instant(() -> transfer.setPower(1)),
                        sequential(
                                waitMs(500),
                                instant(() -> flower.setPosition(FLOWER_DOWN))
                        )
                ),

                follow(follower, intakeCorner()),

                waitMs(intakeTime2),

                follow(follower, cornerToBackupHalfway()),
                instant(() -> flower.setPosition(FLOWER_UP)),
                waitMs(500),

                parallel(
//                        follow(follower, cornerToBackup()),
                        instant(() -> intake.setPower(0)),
                        instant(() -> transfer.setPower(0))
                ),
                waitMs(300),

                parallel(
                        follow(follower, scoreflower1()),
                        instant(() -> intake.setPower(0.6)),
                        instant(() -> transfer.setPower(1))
                ),


                instant(() -> blocker.setPosition(blockerUP)),

                waitMs(launchTime1),
                instant(() -> intake.setPower(0)),
                waitMs(intakeBackTime),
                instant(() -> intake.setPower(0.6)),
                waitMs(launchTime2),


                instant(() -> blocker.setPosition(blockerDOWN)),



                        follow(follower, scoreToLineup()),







                // line up to intake the first flower, put the blocker back down and put the flower ramp down 0.5 sec into the path
                parallel(
                        follow(follower, lineupFlower1()),
                        sequential(
                                waitMs(500),
                                instant(() -> flower.setPosition(FLOWER_DOWN))
                        )
                ),

                parallel(
                        follow(follower, intakeflower1()),
                        instant(() -> intake.setPower(0.6)),
                        instant(() -> transfer.setPower(1))
                ),

                // wait for the pollen to be intaked
                waitMs(intakeTime1),
       follow(follower, flowerShakeForward1()),
                waitMs(flowerWait),
              follow(follower, flowerShakeBack1()),
                waitMs(intakeTime2),


                // back up to make sure your next path clears your alliance partner
                parallel(
                        follow(follower, backup()),
                        instant(() -> intake.setPower(0)),
                        instant(() -> transfer.setPower(0))
                ),

                parallel(
                        follow(follower, scoreflower1()),
                        instant(() -> intake.setPower(0.6)),
                        instant(() -> transfer.setPower(1))
                ),

                // move the blocker up to launch the pollen, wait until it's finished launching before moving
                instant(() -> blocker.setPosition(blockerUP)),

                waitMs(launchTime1),
                instant(() -> intake.setPower(0)),
                waitMs(intakeBackTime),
                instant(() -> intake.setPower(0.6)),
                waitMs(launchTime2),

                parallel(
                        follow(follower, intakeflower2()),
                        instant(() -> blocker.setPosition(blockerDOWN))
                ),

                // wait for the pollen to be intaked
                waitMs(intakeTime1),
                follow(follower, flowerShakeForward2()),
                waitMs(flowerWait),
                follow(follower, flowerShakeBack2()),
                waitMs(intakeTime2),

                follow(follower, scoreflower2()),

                // move the blocker up to launch the pollen, wait until it's finished launching before moving
                instant(() -> blocker.setPosition(blockerUP)),

                waitMs(launchTime1),
                instant(() -> intake.setPower(0)),
                waitMs(intakeBackTime),
                instant(() -> intake.setPower(0.6)),
                waitMs(launchTime2),

                // park and shut it all down
                parallel(
                        follow(follower, park()),
                        instant(() -> blocker.setPosition(blockerDOWN)),
                        instant(() -> flower.setPosition(FLOWER_UP)),
                        instant(() -> intake.setPower(0)),
                        instant(() -> transfer.setPower(0)),
                        instant(() -> desiredFlywheelVel = 0.0)
                )
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        flower = hardwareMap.get(Servo.class, "flower");
        flower.setPosition(FLOWER_UP);
        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setPosition(blockerDOWN);
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        transfer.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setDirection(DcMotor.Direction.REVERSE);

        desiredFlywheelVel = 0.0;
        integralSum = 0.0;
        lastError = 0.0;
        lastTargetVel = 0.0;
    }

    @Override
    public void start() {
        pidTimer.reset();
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        double flywheelPower = updateFlywheelPidf();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Flywheel", "Target: %.0f | Actual: %.0f | Power: %.2f",
                desiredFlywheelVel, flywheel.getVelocity(), flywheelPower);
        telemetry.update();
    }

    @Override
    public void stop() {
        desiredFlywheelVel = 0.0;
        flywheel.setPower(0.0);
    }
}
