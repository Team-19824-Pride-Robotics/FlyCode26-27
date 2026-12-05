package org.firstinspires.ftc.teamcode.autos;
import com.pedropathing.api.Paths;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.Command;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.groups.Groups.sequential;

@Autonomous
public class autoOne extends OpMode{

    private Follower follower; // Add this
    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose scorepreloads = poseFactory.of(56, 12, 90);
    private final Pose movetoflower1Start = poseFactory.of(56, 12, 180);
    private final Pose movetoflower1 = poseFactory.of(18, 47, 180);
    private final Pose intakeflower1 = poseFactory.of(12, 47, 180);
    private final Pose backup = poseFactory.of(18, 47, 180);
    private final Pose scoreflower1Start = poseFactory.of(18, 47, 180);
    private final Pose scoreflower1 = poseFactory.of(43.4584, 119.8131, 120);
    private final Pose intakeflower2 = poseFactory.of(46.58, 128.8455, 90);
    private final Pose backup2Start = poseFactory.of(46.58, 128.8455, 90);
    private final Pose backup2 = poseFactory.of(43.6831, 120.2563, 120);
    private final Pose parkStart = poseFactory.of(43.6831, 120.2563, 0);
    private final Pose park = poseFactory.of(9.6469, 120.6034, 0);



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
    private Path scoreflower1() {
        return Paths.line(scoreflower1Start, scoreflower1).linear(scoreflower1Start, scoreflower1);
    }

    private Path intakeflower2() {
        return Paths.line(scoreflower1, intakeflower2).constant(intakeflower2);
    }
    private Path backup2() {
        return Paths.line(backup2Start, backup2).linear(backup2Start, backup2);
    }
    private Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }

    private Command autoRoutine() {
        return sequential(
                follow(follower, scorepreloads()),
                follow(follower, movetoflower1()),
                follow(follower, intakeflower1()),
                follow(follower, backup()),
                follow(follower, scoreflower1()),
                follow(follower, intakeflower2()),
                follow(follower, backup2()),
                follow(follower, park())

        );
    }





    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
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
        telemetry.update();
    }








}
