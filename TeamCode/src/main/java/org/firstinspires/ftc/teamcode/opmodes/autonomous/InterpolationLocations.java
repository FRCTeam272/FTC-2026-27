package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.controllers.Interpolation;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotOpMode;

@Utility
public class InterpolationLocations extends RobotOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees(); // to work in degrees!

    private final Pose startRight = poseFactory.of(47.59 + RobotConstants.SIDE_OFFSET, RobotConstants.FRONT_OFFSET, 270);
    private final Pose Location1 = poseFactory.of(58, RobotConstants.FRONT_OFFSET, 270);
    private final Pose Location2 = poseFactory.of(58, 24, 270);
    private final Pose Location3helper = poseFactory.of(RobotConstants.ROTATION_OFFSET, 24, 0);
    private final Pose Location3 = poseFactory.of(RobotConstants.ROTATION_OFFSET, 24, Math.toDegrees(Interpolation.getAngleToNearestHive(Location3helper)));
    private final Pose Location4helper = poseFactory.of(RobotConstants.ROTATION_OFFSET, RobotConstants.FRONT_OFFSET, 0);
    private final Pose Location4 = poseFactory.of(RobotConstants.ROTATION_OFFSET, RobotConstants.FRONT_OFFSET, Math.toDegrees(Interpolation.getAngleToNearestHive(Location4helper)));


    public Path toLocation1() {
        return line(startRight, Location1).linear(startRight, Location1);
    }
    public Path toLocation2() {
        return line(Location1, Location2).linear(Location1, Location2);
    }
    public Path toLocation3() {
        return line(Location2, Location3).linear(Location2, Location3);
    }
    public Path toLocation4() {
        return line(Location3, Location4).linear(Location3, Location4);
    }


    @Override
    public void init() {
        super.init();

        drivetrain.follower.setPose(startRight);
        drivetrain.follower.update();
    }

    /*  AVAILABLE COMMANDS

    instant(flywheel::on) -- turns on the flywheel at the beginning of the auto
    waitUntil(flywheel::atTarget) -- waits until the flywheel is at the target velocity
    intake.launch3() -- feeds balls into the launcher for 2 seconds
    instant(intake::intake) -- starts the intake sequence - it will run until it gets 3 balls, make sure to turn it off manually as a safeguard!
    instant(intake::off) -- turns off the intake
    waitMs(2000) -- waits for 2 seconds (2000 Milli-Seconds)
    vision.checkIfRightHiveUp(alliance()) //waits until the right hive is up and then returns true. Can also do Left Hive

    sequential( - does each command in list order
    parallel( - does each command at the same time, waiting until all finish before moving on
    race( - like parallel, but as soon as 1 finishes, it cancels the others and moves on

     */

    @Override
    public void start() {
        schedule(
                sequential(
                        follow(drivetrain.follower, toLocation1()),
                                waitMs(3000),
                        follow(drivetrain.follower, toLocation2()),
                                waitMs(3000),
                        follow(drivetrain.follower, toLocation3()),
                                waitMs(3000),
                        follow(drivetrain.follower, toLocation4()),
                                waitMs(3000)
        ));
    }

    @Override
    public void loop(){
        wrapLoop(() -> {
            context.telemetry.addData("Follower mode", drivetrain.follower.isBusy());

            // add your other methods needed in the loop here
        });


    }
}
