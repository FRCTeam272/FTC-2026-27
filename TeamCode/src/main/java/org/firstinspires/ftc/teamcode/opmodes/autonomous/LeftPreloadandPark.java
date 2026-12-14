package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.util.RobotConstants.FRONT_OFFSET;
import static org.firstinspires.ftc.teamcode.util.RobotConstants.HIVE_X;
import static org.firstinspires.ftc.teamcode.util.RobotConstants.SIDE_OFFSET;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.controllers.ShootingController;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotOpMode;

@Autonomous
public class LeftPreloadandPark extends RobotOpMode {

    private ShootingController shootingController;
    private final PoseFactory poseFactory = PoseFactory.degrees(); // to work in degrees!

    private final Pose start = poseFactory.of(50.375 + SIDE_OFFSET, 141.5 - FRONT_OFFSET, 90);
    private final Pose toLaunchPreload = poseFactory.of(HIVE_X, 141.5 - FRONT_OFFSET, 90);

    private final Pose toPark = poseFactory.of(12, 120, 90); // 93 for Right Side of park zone, 122 for Left Side
    private final Pose toParkControl1 = poseFactory.of(71, 100, 0);


    /* Path Options
    public Path toLaunchPreload() {
        return Paths.line(start, toLaunchPreload)
        .constant(toLaunchPreload)
        .with(                                                          // use only the ones you need!
                        Constants.foresightConfig.maxPathSpeed.at(0.8), // sets max path speed to 0.8 of max velocity
                        Constants.foresightConfig.maxDecelerationScale.at(0.75),  // sets max deceleration to 0.75 of max velocity
                        Constants.foresightConfig.headingDriveRatio.at(0.7) // sets heading drive ratio to 0.7
                );
    }
    */

    public Path toLaunchPreload() {
        return Paths.line(start, toLaunchPreload).constant(toLaunchPreload);
    }

    public Path toPark() {
        return Paths.curve(toLaunchPreload, toParkControl1, toPark).linear(toLaunchPreload, toPark);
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
    .with(Constants.foresightConstants.maxPathSpeed.at(0.5))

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
                        waitMs(3000),
                        //Check to see if left hive is up, give up after 8 seconds
                        race(
                                sequential(
                                        waitUntil(vision::leftHiveIsUp),
                                        say("Left Hive is up")
                                ),
                                waitMs(8000)
                        ),
                        intake.launchBalls(0,2500),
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
