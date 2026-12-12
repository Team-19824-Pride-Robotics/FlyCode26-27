package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Configurable
@Autonomous
public class autoThree extends OpMode {

    private Follower follower;
    private Servo flower, blocker;
    private DcMotorEx flywheel;
    private DcMotor intake, transfer;

    private static final double FLOWER_UP = 0.74;
    private static final double FLOWER_DOWN = 0.20;
    private static final double blockerUp = 0.5;
    private static final double blockerDown = 0.36;



    //flower one and two time have to do with how long the auto intakes at the flower
    private static final int flowerOneTime = 600;
    private static final int flowerTwoTime = 600;


    //flower wait has to do with how long the robot waits to give time for the flower thing to flip up/down (should be short)
    private static final int flowerWait = 150;

    //target velocity for flywheel
    private static final int shootingSpeed = 1500;
    //idle velocity for flywheel
    private static final int flywheelIdle = 750;

//how long the flywheel gets to spin up to target velocity
    private static final int spinUpWait = 1000;

    //how long we wait for the robot to shoot all 4 balls
    private static final int shootingTime = 1500;

    //ignore this
private final String  fillerValue = "!";



//POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE POSE




    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose scorepreloads = poseFactory.of(56, 12, 90);
    private final Pose movetoflower1Start = poseFactory.of(56, 12, 180);
    private final Pose movetoflower1 = poseFactory.of(18, 47, 180);
    private final Pose intakeflower1 = poseFactory.of(12, 47, 180);
    private final Pose backup = poseFactory.of(18, 47, 180);
    private final Pose scoreflower1Start = poseFactory.of(18, 47, 180);
    private final Pose scoreflower1 = poseFactory.of(57.0794, 128.2077, 270);
    private final Pose scoreflower1Control1 = poseFactory.of(33.4434, 122.0699, 0);
    private final Pose movetoflower2Start = poseFactory.of(57.0794, 128.2077, 270);
    private final Pose movetoflower2 = poseFactory.of(46.6711, 120.78, 90);
    private final Pose intakeflower2 = poseFactory.of(46.58, 128.8455, 90);
    private final Pose backup2Start = poseFactory.of(46.58, 128.8455, 90);
    private final Pose backup2 = poseFactory.of(43.6831, 120.2563, 120);

    private final Pose scoreflower2Start = poseFactory.of(46.6913, 120.78, 90);
    private final Pose scoreflower2 = poseFactory.of(57.0781, 128.2, 270);
    private final Pose parkStart = poseFactory.of(43.6831, 120.2563, 0);
    private final Pose park = poseFactory.of(9.6469, 120.6034, 0);









    //PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS PATHS

    private Path scorepreloads() {
        return Paths.line(start, scorepreloads).linear(start, scorepreloads);
    }

    private Path movetoflower1() {
        return Paths.line(movetoflower1Start, movetoflower1).linear(movetoflower1Start, movetoflower1);
    }

    private Path intakeflower1() {
        return Paths.line(movetoflower1, intakeflower1).constant(intakeflower1);
    }

    private Path backup() {
        return Paths.line(intakeflower1, backup).constant(backup);
    }

    public Path scoreflower1() {
        return Paths.curve(scoreflower1Start, scoreflower1Control1, scoreflower1).linear(scoreflower1Start, scoreflower1);
    }

    public Path movetoflower2() {
        return Paths.line(movetoflower2Start, movetoflower2).linear(movetoflower2Start, movetoflower2);
    }

    private Path intakeflower2() {
        return Paths.line(scoreflower1, intakeflower2).constant(intakeflower2);
    }

    private Path backup2() {
        return Paths.line(backup2Start, backup2).linear(backup2Start, backup2);
    }

    public Path scoreflower2() {
        return Paths.line(scoreflower2Start, scoreflower2).linear(scoreflower2Start, scoreflower2);
    }

    private Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }








    //COMMANDS COMMANDS COMMANDS COMMANDS COMMANDS COMMANDS COMMANDS COMMANDS COMMANDS COMMANDS COMMANDS COMMANDS COMMANDS COMMANDS COMMANDS

    private Command shoot(){
       return sequential(
                instant(() -> flywheel.setVelocity(shootingSpeed)),
                instant(() -> blocker.setPosition(blockerUp)),
                waitMs(spinUpWait),
                instant(() -> transfer.setPower(1)),
                instant(() -> intake.setPower(1)),
                waitMs(shootingTime),
                instant(() -> {
                    flywheel.setVelocity(flywheelIdle);
                    blocker.setPosition(blockerDown);
                    intake.setPower(0);
                    transfer.setPower(0);

                } )
        );
    }

    private Command intake(){
        return sequential(
                instant(() -> {

                    intake.setPower(1);
                    transfer.setPower(1);
                } )

                );
    }

    private Command intakeOff(){
        return sequential(
                instant(() -> {

                    intake.setPower(0);
                    transfer.setPower(0);
                } )

        );
    }

    private Command flowerUp(){
        return sequential(
                instant(() -> flower.setPosition(FLOWER_UP)),
               waitMs(flowerWait)
        );
    }
    private Command flowerDown(){
        return sequential(
                instant(() -> flower.setPosition(FLOWER_DOWN)),
                waitMs(flowerWait)
        );
    }







    //AUTO PATHING AUTO PATHING AUTO PATHING AUTO PATHING AUTO PATHING AUTO PATHING AUTO PATHING AUTO PATHING AUTO PATHING AUTO PATHING AUTO PATHING
    private Command autoRoutine() {
        return sequential(

                //moves forward so robot is in scoring position
                follow(follower, scorepreloads()),

                //runs all necessary commands to shoot (and also turns them off after)
                shoot(),

                //runs path to set up flower while lowering flower intake thingy
            parallel(

                     follow(follower, movetoflower1()),
                        flowerDown()

                 ),

                //turns on intake and transfer
                intake(),

                //moves to intake the balls
                follow(follower, intakeflower1()),

                //waits an X amount of time to give robot to intake pollen
                waitMs(flowerOneTime),

                //backs up and turns intake off
                parallel(

                        follow(follower, backup()),
                        intakeOff()

                ),

                //brings flower thingy back up ( waited to not hit flower with thing when we swing up)
                //moves to shoot the balls picked up from the first flower
                parallel(

                        follow(follower, scoreflower1()),
                        flowerUp()

                ),

                //shoots again
                shoot(),

                //gets in position to pickup flower and brings flower thing down again
                parallel(

                        follow(follower, movetoflower2()),
                        flowerDown()

                ),

                //turns intake and transfer on
                intake(),

                //moves forward to pick up balls once more
                follow(follower, intakeflower2()),

                //gives robot times to intake the balls once more
                waitMs(flowerTwoTime),

                //backs up and stops intaking
                parallel(

                        follow(follower, backup2()),
                        intakeOff()

                ),

                //moves flower thing back up
                flowerUp(),

                //moves to score 2nd set of balls
                follow(follower, scoreflower2()),

                //Shoots balls (tips 2nd time?)
                shoot(),

                //parks
                follow(follower, park())



                //Good luck Saturday crew! i should be available if you need to text me - Ivan (if it is a code question please send a photo of the code in question)
        );
    }



    //INIT % TELEMETERY INIT % TELEMETERY INIT % TELEMETERY INIT % TELEMETERY INIT % TELEMETERY INIT % TELEMETERY INIT % TELEMETERY INIT % TELEMETERY
    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();


        flywheel = hardwareMap.get(DcMotorEx.class, "launch");
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        flower = hardwareMap.get(Servo.class, "flower1");
        blocker = hardwareMap.get(Servo.class, "blocker");
        flower.setPosition(FLOWER_UP);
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
        telemetry.addData("good luck caption", fillerValue);
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }
}
