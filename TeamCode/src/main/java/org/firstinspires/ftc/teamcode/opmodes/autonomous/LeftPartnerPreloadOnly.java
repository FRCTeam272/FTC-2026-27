package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.controllers.ShootingController;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotOpMode;

@Disabled
@Autonomous
public class LeftPartnerPreloadOnly extends RobotOpMode {
    private ElapsedTime autoTimer = new ElapsedTime();

    private ShootingController shootingController;

    private final PoseFactory poseFactory = PoseFactory.degrees(); // to work in degrees!

    private final Pose toParkDynamic = poseFactory.of(6 + RobotConstants.FRONT_OFFSET, 93, 180);

    private final Pose start = poseFactory.of(56.75, 133.75, 90);
    private final Pose toLaunchPreload = poseFactory.of(50, 120, 100);
    private final Pose loadLeftFlowerStart = poseFactory.of(50, 120, 100);
    private final Pose loadLeftFlower = poseFactory.of(46.75, 127.75, 90);
    private final Pose toLaunchLeftStart = poseFactory.of(46.75, 127.75, 90);
    private final Pose toLaunchLeft = poseFactory.of(50, 120, 100);
    private final Pose toLoadCenterFlower = poseFactory.of(20, 46.75, 180);
    private final Pose toLoadCenterFlowerControl1 = poseFactory.of(2, 108, 0);
    private final Pose toLoadCenterFlowerControl2 = poseFactory.of(48, 46.75, 0);
    private final Pose loadCenterFlower = poseFactory.of(12, 46.75, 180);
    private final Pose toLaunchRightStart = poseFactory.of(12, 46.75, 180);
    private final Pose toLaunchRight = poseFactory.of(36, 12, 240);
    private final Pose toLoadWall = poseFactory.of(24, 8, 180);
    private final Pose loadWall = poseFactory.of(7.75, 7.75, 180);
    private final Pose toLaunchRight2Start = poseFactory.of(7.75, 7.75, 180);
    private final Pose toLaunchRight2 = poseFactory.of(36, 12, 240);
    private final Pose toPark = poseFactory.of(12, 96, -74.0546);

    /** GOING IT ALONE Coordinates */

    private final Pose toLaunchRightGIA = poseFactory.of(58, 32, 270);
    private final Pose toLaunchRightGIAControl1 = poseFactory.of(62, 120, 0);
    private final Pose returnToLeftGIA = poseFactory.of(46.75, 120, 90);
    private final Pose returnToLeftGIAControl1 = poseFactory.of(62, 120, 0);

    private final Pose toLaunchLeft2GIA = poseFactory.of(58, 125, 90);
    private final Pose toLaunchLeft2GIAControl1 = poseFactory.of(38.75, 46.75, 0);
    private final Pose toLaunchLeft2GIAControl2 = poseFactory.of(10.75, 122.75, 0);
    private final Pose toLaunchLeft2GIASegment1Start = poseFactory.of(58, 125, 180);
    private final Pose toLaunchLeft2GIASegment1End = poseFactory.of(58, 125, 90);
    private final Pose toLaunchLeft2GIASegment3Start = poseFactory.of(58, 125, 54.0923);
    private final Pose toLaunchLeft2GIASegment3End = poseFactory.of(58, 125, 90);
    private final Pose toLoadWallGIA = poseFactory.of(22.75, 9, -180);
    private final Pose toLoadWallGIAControl1 = poseFactory.of(0, 135, 0);
    private final Pose toLoadWallGIAControl2 = poseFactory.of(56, 4, 0);
    private final Pose toLoadWallGIASegment1Start = poseFactory.of(22.75, 9, 90);
    private final Pose toLoadWallGIASegment1End = poseFactory.of(22.75, 9, 270);
    private final Pose toLoadWallGIASegment3Start = poseFactory.of(22.75, 9, -86.5516);
    private final Pose toLoadWallGIASegment3End = poseFactory.of(22.75, 9, 180);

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

    /** INITIAL ROUTINE */
    public Path toLaunchPreload() {
        return Paths.line(start, toLaunchPreload).linear(start, toLaunchPreload);
    }

    /** PARTNER FLIPPED IT */
    public Path loadLeftFlower() {
        return Paths.line(loadLeftFlowerStart, loadLeftFlower).linear(loadLeftFlowerStart, loadLeftFlower);
    }

    public Path toLaunchLeft() {
        return Paths.line(toLaunchLeftStart, toLaunchLeft).linear(toLaunchLeftStart, toLaunchLeft);
    }

    public Path toLoadCenterFlower() {
        return Paths.curve(toLaunchLeft, toLoadCenterFlowerControl1, toLoadCenterFlowerControl2, toLoadCenterFlower).tangent();
    }

    public Path loadCenterFlower() {
        return Paths.line(toLoadCenterFlower, loadCenterFlower).constant(loadCenterFlower);
    }

    public Path toLaunchRight() {
        return Paths.line(toLaunchRightStart, toLaunchRight).linear(toLaunchRightStart, toLaunchRight);
    }

    public Path toLoadWall() {
        return Paths.line(toLaunchRight, toLoadWall).constant(toLoadWall);
    }

    public Path loadWall() {
        return Paths.line(toLoadWall, loadWall).constant(loadWall);
    }

    public Path toLaunchRight2() {
        return Paths.line(toLaunchRight2Start, toLaunchRight2).linear(toLaunchRight2Start, toLaunchRight2);
    }

    public Path toPark() {
        return Paths.line(toLaunchRight2, toPark).reverseTangent();
    }

    /** GOING IT ALONE */
    public Path toLaunchRightGIA() {
        return Paths.curve(toLaunchPreload, toLaunchRightGIAControl1, toLaunchRightGIA).constant(toLaunchRightGIA);
    }

    public Path returnToLeftGIA() {
        return Paths.curve(toLaunchRightGIA, returnToLeftGIAControl1, returnToLeftGIA).constant(returnToLeftGIA);
    }

    public Path loadLeftFlowerGIA() {
        return Paths.line(returnToLeftGIA, loadLeftFlower).constant(loadLeftFlower);
    }

    // Skip here, using paths from the Success group to launch after loading left flower, then drive to center flower

    public Path toLaunchLeft2GIA() {
        return Paths.curve(loadCenterFlower, toLaunchLeft2GIAControl1, toLaunchLeft2GIAControl2, toLaunchLeft2GIA).heading(Interpolator.piecewise().until(0.25, Interpolator.linear(toLaunchLeft2GIASegment1Start, toLaunchLeft2GIASegment1End)).until(0.75, Interpolator.tangent).until(1, Interpolator.linear(toLaunchLeft2GIASegment3Start, toLaunchLeft2GIASegment3End)));
    }

    public Path toLoadWallGIA() {
        return Paths.curve(toLaunchLeft2GIA, toLoadWallGIAControl1, toLoadWallGIAControl2, toLoadWallGIA).heading(Interpolator.piecewise().until(0.25, Interpolator.linear(toLoadWallGIASegment1Start, toLoadWallGIASegment1End)).until(0.75, Interpolator.tangent).until(1, Interpolator.linear(toLoadWallGIASegment3Start, toLoadWallGIASegment3End)));
    }

    // skip here, using path from the success group to load wall balls and launch from right, then park


    Command autoRoutine() {

        Command initialRoutine = sequential(
                //Turn on Flywheel, drop wedge to be prepared
                instant(flywheel::on),
                follow(drivetrain.follower, toLaunchPreload()),
                instant(flowerWedge::down),

                //Check to see if left hive is up, give up after 10 seconds
                say("hive check"),
                race(
                        vision.checkIfLeftHiveUp(),
                        waitMs(10000)
                )

        );
        // Success! Partner flipped the hive, launch Preload
        Command partnerFlippedIt = sequential(
                say("hive flipped"),
                intake.launchBalls(4,2500),

                // go to left Flower, intake from flower
                parallel(
                    follow(drivetrain.follower, loadLeftFlower()),
                        intake.intakeBalls(4,2500)),

                // back away from flower, raise wedge, go back to launch position and launch Round2
                follow(drivetrain.follower, toLaunchLeft()),
                parallel(
                        instant(flowerWedge::up),
                        intake.launchBalls(4,2500)
                ),

                // head to Center Flower, drop wedge, load from flower
                follow(drivetrain.follower, toLoadCenterFlower()),
                parallel(
                        instant(flowerWedge::down),
                        follow(drivetrain.follower, loadCenterFlower())

                ),

                // drive to Right Launch, staying away from partner,
                // while driving, wait half a second and then raise wedge
                parallel(
                        follow(drivetrain.follower, toLaunchRight()),
                        sequential(
                                waitMs(500),
                                instant(flowerWedge::up)
                        )
                ),

                //Check to see if left hive is up, give up after 5 seconds
                say("hive check"),
                race(
                        vision.checkIfLeftHiveUp(),
                        waitMs(5000)
                ),

                intake.launchBalls(4,2500),

                // load from wall, then launch round 2
                follow(drivetrain.follower, toLoadWall()),
                parallel(
                        follow(drivetrain.follower, loadWall()),
                        intake.intakeBalls(4, 2500)
                ),
                follow(drivetrain.follower, toLaunchRight2()),
                intake.launchBalls(4, 2500),
                follow(drivetrain.follower, toPark()),
                instant(flywheel::off)
        );

        // Looks like partner didn't flip the hive, gotta go it alone
        Command goingItAlone = sequential(
                say("going it alone"),
                // raise wedge, go under hive to right launch position
                instant(flowerWedge::up),
                follow(drivetrain.follower, toLaunchRightGIA()),
                intake.launchBalls(4,2500),
                follow(drivetrain.follower, returnToLeftGIA()),

                // go to left Flower, intake from flower
                instant(flowerWedge::down),
                parallel(
                        follow(drivetrain.follower, loadLeftFlowerGIA()),
                        intake.intakeBalls(4,2500)),

                // back away from flower, raise wedge, go back to launch position and launch Round2
                follow(drivetrain.follower, toLaunchLeft()),
                parallel(
                        instant(flowerWedge::up),
                        intake.launchBalls(4,2500)
                ),

                // head to Center Flower, drop wedge, load from flower
                follow(drivetrain.follower, toLoadCenterFlower()),
                parallel(
                        instant(flowerWedge::down),
                        follow(drivetrain.follower, loadCenterFlower())

                ),

                // drive to Left Launch, staying away from partner,
                // while driving, wait half a second and then raise wedge
                parallel(
                        follow(drivetrain.follower, toLaunchLeft2GIA()),
                        sequential(
                                waitMs(500),
                                instant(flowerWedge::up)
                        )
                ),
                intake.launchBalls(4, 2500),

                // drive to load wall, staying away from partner
                follow(drivetrain.follower, toLoadWallGIA()),
                parallel(
                        follow(drivetrain.follower, loadWall()),
                        intake.intakeBalls(4, 2500)
                ),
                // drive to launch right, stay away from partner, then launch and park
                follow(drivetrain.follower, toLaunchRight2()),
                intake.launchBalls(4, 2500),
                follow(drivetrain.follower, toPark())

                );

        Command dynamicParkPath = sequential(

                lazy(() -> {
                    Pose now = drivetrain.follower.pose();
                    Pose dynamicParkControl = new Pose(0,0,0);

                    if (now.y() <= 40) {
                        // in right half of field, use a wide path through x=15, y=35
                        dynamicParkControl = new Pose(15, 35, now.heading());
                    }
                    if (now.y() >= 100) {
                        // in left half of field, use a path through x=40, y=100
                        dynamicParkControl = new Pose(40, 100, now.heading());
                    }
                    else {
                        if (now.x() <= 56) {
                            // next to hive, go to park via x=12, y=141.5/2
                            dynamicParkControl = new Pose(12, 141.5/2, now.heading());
                        } else {
                            // under hive, get out via x=70, y=130
                            dynamicParkControl = new Pose(70, 130, now.heading());
                        }
                    }

                    Path toParkDynamicPath = curve(now, dynamicParkControl, toParkDynamic).linear(now, toParkDynamic);
                    return follow(drivetrain.follower, toParkDynamicPath);
                })

        );

        return sequential(
                instant(autoTimer::reset),
                race(
                        waitMs(27000),
                                sequential(
                                        initialRoutine,
                                        conditional(
                                                vision::leftHiveIsUp,
                                                partnerFlippedIt,
                                                goingItAlone
                                        )

                ),
                        say("parking"),
                dynamicParkPath //Ditches to park via path dependent on where it is currently located
        ));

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
    waitMs(2000) -- waits for 2 seconds (2000 Milli-Seconds)
    vision.checkIfRightHiveUp(alliance()) //waits until the right hive is up and then returns true. Can also do Left Hive

    sequential( - does each command in list order
    parallel( - does each command at the same time, waiting until all finish before moving on
    race( - like parallel, but as soon as 1 finishes, it cancels the others and moves on

     */

    @Override
    public void start() {
        schedule(
                autoRoutine());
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
