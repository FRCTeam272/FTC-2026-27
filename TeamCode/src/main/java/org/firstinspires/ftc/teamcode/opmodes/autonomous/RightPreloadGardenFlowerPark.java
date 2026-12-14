package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.util.RobotConstants.FLOWER_WEDGE_OFFSET;
import static org.firstinspires.ftc.teamcode.util.RobotConstants.FRONT_OFFSET;
import static org.firstinspires.ftc.teamcode.util.RobotConstants.HIVE_X;
import static org.firstinspires.ftc.teamcode.util.RobotConstants.SIDE_BUMPER_OFFSET;
import static org.firstinspires.ftc.teamcode.util.RobotConstants.SIDE_OFFSET;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.controllers.ShootingController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotOpMode;

@Autonomous
public class RightPreloadGardenFlowerPark extends RobotOpMode {

    private ShootingController shootingController;
    private final PoseFactory poseFactory = PoseFactory.degrees(); // to work in degrees!

    private final Pose start = poseFactory.of(47.25 + SIDE_OFFSET, FRONT_OFFSET, 270);
    private final Pose toLaunchPreload = poseFactory.of(HIVE_X, FRONT_OFFSET, 270);
    private final Pose toLoadWall = poseFactory.of(10, FRONT_OFFSET, 270);
    private final Pose toLoadWallControl1 = poseFactory.of(40, 26, 0);
    private final Pose loadWall = poseFactory.of(SIDE_BUMPER_OFFSET+0.5, FRONT_OFFSET, 270);
    private final Pose loadWallControl1 = poseFactory.of(9, 17, 0);
    private final Pose toLaunchRight = poseFactory.of(HIVE_X, 12, 270);
    private final Pose toLaunchRightControl1 = poseFactory.of(34, 26, 0);
    private final Pose toLoadCenterFlower = poseFactory.of(22.5, 46.75, 180);
    private final Pose loadCenterFlower = poseFactory.of(FLOWER_WEDGE_OFFSET + 1.75, 46.75, 180);
    private final Pose flowerShimmyBack = poseFactory.of(FLOWER_WEDGE_OFFSET+3.5, 46.75, 180);
    private final Pose flowerShimmyForward = poseFactory.of(FLOWER_WEDGE_OFFSET +1.75, 46.75, 180);
    private final Pose toLaunchRight2 = poseFactory.of(HIVE_X, 12, 270);
    private final Pose toLaunchRight2Control1 = poseFactory.of(30, 50, 0);
    private final Pose toLaunchRight2Segment1Heading = poseFactory.of(58, 12, 180);
    private final Pose toLaunchRight2Segment2Start = poseFactory.of(58, 12, 180);
    private final Pose toLaunchRight2Segment2End = poseFactory.of(58, 12, 270);
    private final Pose toPark = poseFactory.of(6 + SIDE_OFFSET, 93, 270); // 93 for Right Side of park zone, 122 for Left Side
    private final Pose toParkControl1 = poseFactory.of(58, 36, 0);
    private final Pose toParkControl2 = poseFactory.of(6 + SIDE_OFFSET, 36, 0);
    private final Pose toParkSegment1Heading = poseFactory.of(12, 92, 270);

    /* Path Options
    public Path toLaunchPreload() {
        return Paths.line(start, toLaunchPreload)
        .constant(toLaunchPreload)
        .with(                                                          // use only the ones you need!
                        Constants.foresightConfig.maxPathSpeed.at(0.8), // sets max path speed to 0.8 of max velocity
                        Constants.foresightConfig.maxDecelerationScale.at(0.75),  // sets max deceleration to 0.75 of max velocity
                        Constants.foresightConfig.headingDriveRatio.at(0.7) // sets heading drive ratio to 0.7

                        // Allows parametric completion earlier (default is 0.025, meaning t >= 0.975)
        Constants.foresightConfig.parametricTConstraint.at(0.15),
        // Shortens the settling window once parametric completion is reached (default is 100ms)
        Constants.foresightConfig.timeoutConstraint.at(50.0)
                );
    }
    */

    public Path toLaunchPreload() {
        return Paths.line(start, toLaunchPreload).constant(toLaunchPreload);
    }

    public Path toLoadWall() {
        return Paths.curve(toLaunchPreload, toLoadWallControl1, toLoadWall).constant(toLoadWall)
                .with(
                        // Allows parametric completion earlier (default is 0.025, meaning t >= 0.975)
                        Constants.foresightConfig.parametricTConstraint.at(0.15),
                        // Shortens the settling window once parametric completion is reached (default is 100ms)
                        Constants.foresightConfig.timeoutConstraint.at(50.0));
    }

    public Path loadWall() {
        return Paths.curve(toLoadWall, loadWallControl1, loadWall).constant(loadWall)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25),
                        // Allows parametric completion earlier (default is 0.025, meaning t >= 0.975)
                        Constants.foresightConfig.parametricTConstraint.at(0.15),
                        // Shortens the settling window once parametric completion is reached (default is 100ms)
                        Constants.foresightConfig.timeoutConstraint.at(50.0) );
    }

    public Path toLaunchRight() {
        return Paths.curve(loadWall, toLaunchRightControl1, toLaunchRight).linear(loadWall, toLaunchRight);
    }

    public Path toLoadCenterFlower() {
        return Paths.line(toLaunchRight, toLoadCenterFlower).linear(toLaunchRight, toLoadCenterFlower);
    }

    public Path loadCenterFlower() {
        return Paths.line(toLoadCenterFlower, loadCenterFlower).constant(loadCenterFlower)
                .with(
                        // Allows parametric completion earlier (default is 0.025, meaning t >= 0.975)
                        Constants.foresightConfig.parametricTConstraint.at(0.15),
                        // Shortens the settling window once parametric completion is reached (default is 100ms)
                        Constants.foresightConfig.timeoutConstraint.at(50.0)
                );
    }

    public Path flowerShimmyBack() {
        return Paths.line(loadCenterFlower, flowerShimmyBack).constant(flowerShimmyBack)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25));
    }

    public Path flowerShimmyForward() {
        return Paths.line(flowerShimmyBack, flowerShimmyForward).constant(flowerShimmyForward)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25),
                        // Allows parametric completion earlier (default is 0.025, meaning t >= 0.975)
                        Constants.foresightConfig.parametricTConstraint.at(0.15),
                        // Shortens the settling window once parametric completion is reached (default is 100ms)
                        Constants.foresightConfig.timeoutConstraint.at(50.0));
    }

    public Path toLaunchRight2() {
        return Paths.curve(flowerShimmyForward, toLaunchRight2Control1, toLaunchRight2).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(toLaunchRight2Segment1Heading)).until(1, Interpolator.linear(toLaunchRight2Segment2Start, toLaunchRight2Segment2End)));
    }

    public Path toPark() {
        return Paths.curve(toLaunchRight2, toParkControl1, toParkControl2, toPark).heading(Interpolator.piecewise().until(0.1037, Interpolator.constant(toParkSegment1Heading)).until(1, Interpolator.tangent.reverse()));
    }

    @Override
    public void init() {
        RobotConstants.isAuto = true;
        super.init();

        RobotConstants.ballsLoaded = 4;
        shootingController = new ShootingController(context, flywheel);

        drivetrain.follower.setPose(start);
        drivetrain.follower.update();
    }

    /*  AVAILABLE COMMANDS

    say("i am park") -- text to audible speech
    instant(flywheel::on) -- turns on the flywheel at the beginning of the auto
    waitUntil(flywheel::atTarget) -- waits until the flywheel is at the target velocity
    intake.launchBalls(4,2000) -- feeds balls into the launcher for 2 seconds, or 4 balls


    sequential( - does each command in list order
    parallel( - does each command at the same time, waiting until all finish before moving on
    race( - like parallel, but as soon as 1 finishes, it cancels the others and moves on

     */

    @Override
    public void start() {
        schedule(
                sequential(
                        instant(flywheel::on),
                        follow(drivetrain.follower, toLaunchPreload()),
//                        race(
//                                waitUntil(flywheel::atTarget),
//                                waitMs(2500)),
                        waitMs(3000),
                        intake.launchBalls(0,2500),

                        //Drive to garden, load from wall, then drive to LaunchRight
                        parallel(
                                sequential(
                                        follow(drivetrain.follower, toLoadWall()),
                                        follow(drivetrain.follower, loadWall())
                                ),
                                sequential(
                                        waitMs(1000),
                                        intake.intakeBalls(4,3000)
                                )
                        ),
                        follow(drivetrain.follower, toLaunchRight()),

                        //Check to see if right hive is up, assume it is up after 10 seconds, launch balls and drop wedge
                        race(
                                vision.checkIfRightHiveUp(),
                                waitMs(5000)
                        ),
                        intake.launchBalls(4,2500),

                        // Drive to center flower while lowering wedge, load
                        parallel(
                                follow(drivetrain.follower, toLoadCenterFlower()),
                                sequential(
                                        waitMs(500),
                                        instant(flowerWedge::down))),
                        parallel(
                                sequential(
                                        follow(drivetrain.follower, loadCenterFlower()),
                                        follow(drivetrain.follower, flowerShimmyBack()),
                                        follow(drivetrain.follower, flowerShimmyForward()),
                                        follow(drivetrain.follower, flowerShimmyBack()),
                                        follow(drivetrain.follower, flowerShimmyForward())
                                ),
                                intake.intakeBalls(4,3500)),

                        // Drive back to right launch position, raising wedge while driving
                        parallel(
                                follow(drivetrain.follower, toLaunchRight2()),
                                sequential(
                                        waitMs(500),
                                        instant(flowerWedge::up))),

                        // launch last set of balls, go park
                        intake.launchBalls(4,2500),
                        follow(drivetrain.follower, toPark()),
                        instant(flywheel::off)
        ));
    }

    @Override
    public void loop(){
        wrapLoop(() -> {
            context.telemetry.addData("Follower mode", drivetrain.follower.isBusy());

            shootingController.prepareForLocation(
                    drivetrain.follower.pose(),
                    drivetrain.follower.velocity().toVector(),
                    drivetrain.follower.velocity().omega
            );

            if (flywheel.wasShotFiredThisLoop()) {
                leds.signalShotFired().schedule();
            }
        });

    }

    private Command say(String something) {
        return instant(() -> telemetry.speak(something));
    }
}
