package org.firstinspires.ftc.teamcode.autos;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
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
public class autoTwo extends OpMode {

    private Follower follower;
    private Servo flower;
    private DcMotor intake;
    private DcMotor transfer;
    private DcMotorEx flywheel;
    public Servo blocker;

    public static double FLOWER_UP = 0.74;
    public static double FLOWER_DOWN = 0.20;
    public static double blockerUP = 0.5;
    public static double blockerDOWN = 0.36;
    public static long intakeTime = 2000;
    public static long launchTime = 1500;
    public static long spinupTime = 2000;
    public static double targetFlywheelVel = 1500.0;
    public static double velTolerance = 50.0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(56, 8, 270);
    private final Pose scorepreloadsPose = poseFactory.of(56, 12, 270);
    private final Pose lineupFlower1Pose = poseFactory.of(18, 41, 180);
    private final Pose intakeFlower1Pose = poseFactory.of(15, 41, 180);
    private final Pose backupPose = poseFactory.of(18, 41, 180);
    private final Pose scoreFlower1Pose = poseFactory.of(43.4584, 115, 105);
    private final Pose intakeFlower2Pose = poseFactory.of(46.58, 121.8455, 90);
    private final Pose scoreFlower2Pose = poseFactory.of(43.6831, 115.2563, 105);
    private final Pose parkingPose = poseFactory.of(9.6469, 120.6034, 0);

    private Path scorepreloads() {
        return Paths.line(startPose, scorepreloadsPose).linear(startPose, scorepreloadsPose);
    }

    private Path lineupFlower1() {
        return Paths.line(scorepreloadsPose, lineupFlower1Pose).linear(scorepreloadsPose, lineupFlower1Pose);
    }

    private Path intakeflower1() {
        return Paths.line(lineupFlower1Pose, intakeFlower1Pose).constant(intakeFlower1Pose);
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

    private Path scoreflower2() {
        return Paths.line(intakeFlower2Pose, scoreFlower2Pose).linear(intakeFlower2Pose, scoreFlower2Pose);
    }

    private Path park() {
        return Paths.line(scoreFlower2Pose, parkingPose).linear(scoreFlower2Pose, parkingPose);
    }
    private boolean isFlywheelAtSpeed() {
        return flywheel.getVelocity() >= (targetFlywheelVel - velTolerance);
    }
    private Command autoRoutine() {
        return sequential(
                //move up to the first scoring position while starting the flywheel, intake, and transfer
                parallel(

                        follow(follower, scorepreloads()),
                        instant(() -> flywheel.setVelocity(targetFlywheelVel)),
                        instant(() -> intake.setPower(1)),
                        instant(() -> transfer.setPower(1))

                ),

                //wait for the flywheel to get up to speed before launching (with a timeout just in case)
                race(
                        waitUntil(this::isFlywheelAtSpeed),
                        waitMs(spinupTime)
                ),

                //move the blocker up to launch the pollen, wait until it's finished launching before moving
                instant(() -> blocker.setPosition(blockerUP)),

                waitMs(launchTime),

                instant(() -> intake.setPower(0)),
                instant(() -> transfer.setPower(0)),

                //line up to intake the first flower, put the blocker back down and put the flower ramp down 0.5 sec into the path
                parallel(

                        follow(follower, lineupFlower1()),
                        instant(() -> blocker.setPosition(blockerDOWN)),
                        sequential(

                                waitMs(500),
                                instant(() -> flower.setPosition(FLOWER_DOWN))

                        )
                ),

                parallel(

                        follow(follower, intakeflower1()),
                        instant(() -> intake.setPower(1)),
                        instant(() -> transfer.setPower(1))

                ),

                //wait for the pollen to be intaked
                waitMs(intakeTime),

                //back up to make sure your next path clears your alliance partner
                parallel(

                        follow(follower, backup()),
                        instant(() -> intake.setPower(0)),
                        instant(() -> transfer.setPower(0))

                ),


                parallel(

                        follow(follower, scoreflower1()),
                        instant(() -> intake.setPower(1)),
                        instant(() -> transfer.setPower(1))

                ),

                //move the blocker up to launch the pollen, wait until it's finished launching before moving
                instant(() -> blocker.setPosition(blockerUP)),

                waitMs(launchTime),

                parallel(

                        follow(follower, intakeflower2()),
                        instant(() -> blocker.setPosition(blockerDOWN))

                ),

                //wait for the pollen to be intaked
                waitMs(intakeTime),

                follow(follower, scoreflower2()),

                //move the blocker up to launch the pollen, wait until it's finished launching before moving
                instant(() -> blocker.setPosition(blockerUP)),

                waitMs(launchTime),

                //park and shut it all down
                parallel(

                        follow(follower, park()),
                        instant(() -> blocker.setPosition(blockerDOWN)),
                        instant(() -> flower.setPosition(FLOWER_UP)),
                        instant(() -> intake.setPower(0)),
                        instant(() -> transfer.setPower(0)),
                        instant(() -> flywheel.setPower(0))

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
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transfer.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setDirection(DcMotor.Direction.REVERSE);

    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Flywheel Vel", flywheel.getVelocity());
        telemetry.update();
    }
}
