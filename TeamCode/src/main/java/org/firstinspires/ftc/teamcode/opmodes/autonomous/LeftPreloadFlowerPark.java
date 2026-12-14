package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.controllers.Interpolation.getAngleToNearestHive;
import static org.firstinspires.ftc.teamcode.util.RobotConstants.FLOWER_WEDGE_OFFSET;
import static org.firstinspires.ftc.teamcode.util.RobotConstants.FRONT_OFFSET;
import static org.firstinspires.ftc.teamcode.util.RobotConstants.SIDE_OFFSET;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.controllers.ShootingController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotOpMode;

@Autonomous
public class LeftPreloadFlowerPark extends RobotOpMode {

    private ShootingController shootingController;
    private final PoseFactory poseFactory = PoseFactory.degrees(); // to work in degrees!

    private final Pose start = poseFactory.of(50.375 + SIDE_OFFSET, 141.5 - FRONT_OFFSET, 90);
    private final Pose toLaunchPreload = poseFactory.of(50, 120, getAngleToNearestHive(50, 120));
    private final Pose toLaunchPreloadControl1 = poseFactory.of(70, 100, 0);
    private final Pose loadLeftFlower = poseFactory.of(45.5, 141.5-FLOWER_WEDGE_OFFSET-2, 90);
    private final Pose flowerShimmyBack = poseFactory.of(45.5, 141.5-FLOWER_WEDGE_OFFSET-4.25, 90);
    private final Pose flowerShimmyForward = poseFactory.of(45.5, 141.5-FLOWER_WEDGE_OFFSET -2.5, 90);

    private final Pose toLaunchLeft = poseFactory.of(50, 120, getAngleToNearestHive(50, 120));
    private final Pose toLeftPark = poseFactory.of(12, 119, 90);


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
        return Paths.curve(start, toLaunchPreloadControl1, toLaunchPreload).linear(start, toLaunchPreload);
    }

    public Path loadLeftFlower() {
        return Paths.line(toLaunchPreload, loadLeftFlower).linear(toLaunchPreload, loadLeftFlower)
                .with(
                        // Allows parametric completion earlier (default is 0.025, meaning t >= 0.975)
                        Constants.foresightConfig.parametricTConstraint.at(0.15),
                        // Shortens the settling window once parametric completion is reached (default is 100ms)
                        Constants.foresightConfig.timeoutConstraint.at(50.0));
    }

    public Path flowerShimmyBack() {
        return Paths.line(loadLeftFlower, flowerShimmyBack).constant(flowerShimmyBack)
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

    public Path toLaunchLeft() {
        return Paths.line(flowerShimmyForward, toLaunchLeft).linear(flowerShimmyForward, toLaunchLeft);
    }

    public Path toLeftPark() {
        return Paths.line(toLaunchLeft, toLeftPark).linear(toLaunchLeft, toLeftPark);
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
                        parallel(
                                sequential(
                                        waitMs(500),
                                        instant(flowerWedge::down)),

                                follow(drivetrain.follower, toLaunchPreload())
                        ),

                        //Check to see if left hive is up, give up after 8 seconds
                        race(
                                sequential(
                                        waitUntil(vision::leftHiveIsUp),
                                        say("Left Hive is up")
                                ),
                                waitMs(10000)
                        ),
                        intake.launchBalls(0, 3000),

                        // Go to left flower, intake from flower

                        parallel(
                                sequential(
                                        follow(drivetrain.follower, loadLeftFlower()),
                                        follow(drivetrain.follower, flowerShimmyBack()),
                                        follow(drivetrain.follower, flowerShimmyForward()),
                                        follow(drivetrain.follower, flowerShimmyBack()),
                                        follow(drivetrain.follower, flowerShimmyForward())
                                ),
                                intake.intakeBalls(4, 3500)),

                        // back away from flower, raise wedge, launch balls
                        follow(drivetrain.follower, toLaunchLeft()),
                        parallel(
                                instant(flowerWedge::up),
                                intake.launchBalls(4, 2500)
                        ),

                        //go park
                        follow(drivetrain.follower, toLeftPark()),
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
