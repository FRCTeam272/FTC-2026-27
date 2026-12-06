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
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.controllers.ShootingController;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotOpMode;


@Autonomous
public class RightSoloAuto extends RobotOpMode {
    private ElapsedTime autoTimer = new ElapsedTime();

    private ShootingController shootingController;

    private final PoseFactory poseFactory = PoseFactory.degrees(); // to work in degrees!

    private final Pose toParkDynamic = poseFactory.of(6 + RobotConstants.FRONT_OFFSET, 93, 180);

    private final Pose start = poseFactory.of(47.59 + SIDE_OFFSET, FRONT_OFFSET, 270);
    private final Pose toLaunchPreload = poseFactory.of(HIVE_X, FRONT_OFFSET, 270);
    private final Pose toLoadWallStart = poseFactory.of(HIVE_X, FRONT_OFFSET, 270);
    private final Pose toLoadWall = poseFactory.of(24, SIDE_BUMPER_OFFSET, 180);
    private final Pose toLoadWallControl1 = poseFactory.of(40, 26, 0);
    private final Pose loadWallStart = poseFactory.of(24, SIDE_BUMPER_OFFSET, 180);
    private final Pose loadWall = poseFactory.of(FRONT_OFFSET, SIDE_BUMPER_OFFSET, 180);
    private final Pose toLaunchLeft = poseFactory.of(HIVE_X, 125, -270);
    private final Pose toLaunchLeftControl1 = poseFactory.of(36, 36, 0);
    private final Pose toLaunchLeftControl2 = poseFactory.of(12, 120, 0);
    private final Pose toLaunchLeftSegment1Start = poseFactory.of(HIVE_X, 125, 180);
    private final Pose toLaunchLeftSegment1End = poseFactory.of(HIVE_X, 125, 270);
    private final Pose toLaunchLeftSegment3Start = poseFactory.of(HIVE_X, 125, -112.6829);
    private final Pose toLaunchLeftSegment3End = poseFactory.of(HIVE_X, 125, 90);
    private final Pose toLoadLeftFlower = poseFactory.of(46.75, 125, 90);
    private final Pose loadLeftFlower = poseFactory.of(46.75, 141.5 - FLOWER_WEDGE_OFFSET + 2, 90);
    private final Pose toLaunchLeft2 = poseFactory.of(HIVE_X, 125, 90);
    private final Pose toLoadCenterFlowerStart = poseFactory.of(HIVE_X, 125, 90);
    private final Pose toLoadCenterFlower = poseFactory.of(22.5, 46.75, 180);
    private final Pose toLoadCenterFlowerControl1 = poseFactory.of(22, 120, 0);
    private final Pose loadCenterFlower = poseFactory.of(FLOWER_WEDGE_OFFSET + 2, 46.75, 180);
    private final Pose toLaunchRightStart = poseFactory.of(FLOWER_WEDGE_OFFSET + 2, 46.75, 180);
    private final Pose toLaunchRight = poseFactory.of(HIVE_X, 12, 270);
    private final Pose toPark = poseFactory.of(12, 92, -90);
    private final Pose toParkControl1 = poseFactory.of(54, 34, 0);
    private final Pose toParkControl2 = poseFactory.of(12, 50, 0);


    /** INITIAL ROUTINE */
    public Path toLaunchPreload() {
        return Paths.line(start, toLaunchPreload).constant(toLaunchPreload);
    }

    public Path toLoadWall() {
        return Paths.curve(toLoadWallStart, toLoadWallControl1, toLoadWall).linear(toLoadWallStart, toLoadWall);
    }

    public Path loadWall() {
        return Paths.line(loadWallStart, loadWall).linear(loadWallStart, loadWall);
    }

    public Path toLaunchLeft() {
        return Paths.curve(loadWall, toLaunchLeftControl1, toLaunchLeftControl2, toLaunchLeft).heading(Interpolator.piecewise().until(0.252,
                Interpolator.linear(toLaunchLeftSegment1Start, toLaunchLeftSegment1End)).until(0.75,
                Interpolator.tangent.reverse()).until(1,
                Interpolator.linear(toLaunchLeftSegment3Start, toLaunchLeftSegment3End)));
    }

    public Path toLoadLeftFlower() {
        return Paths.line(toLaunchLeft, toLoadLeftFlower).constant(toLoadLeftFlower);
    }

    public Path loadLeftFlower() {
        return Paths.line(toLoadLeftFlower, loadLeftFlower).constant(loadLeftFlower);
    }

    public Path toLaunchLeft2() {
        return Paths.line(loadLeftFlower, toLaunchLeft2).constant(toLaunchLeft2);
    }

    public Path toLoadCenterFlower() {
        return Paths.curve(toLoadCenterFlowerStart, toLoadCenterFlowerControl1, toLoadCenterFlower).linear(toLoadCenterFlowerStart, toLoadCenterFlower);
    }

    public Path loadCenterFlower() {
        return Paths.line(toLoadCenterFlower, loadCenterFlower).constant(loadCenterFlower);
    }

    public Path toLaunchRight() {
        return Paths.line(toLaunchRightStart, toLaunchRight).linear(toLaunchRightStart, toLaunchRight);
    }

    public Path toPark() {
        return Paths.curve(toLaunchRight, toParkControl1, toParkControl2, toPark).reverseTangent();
    }




// /*
    Command autoRoutine() {

        Command initialRoutine = sequential(
                //Turn on Flywheel, wait until it's at speed, launch preload
                instant(flywheel::on),
                follow(drivetrain.follower, toLaunchPreload()),
                waitUntil(flywheel::atTarget),
                intake.launchBalls(4,1500),

                //Drive to garden, load from wall, then drive to LaunchLeft
                follow(drivetrain.follower, toLoadWall()),
                parallel(

                        follow(drivetrain.follower, loadWall()),
                        intake.intakeBalls(4,500)),
                follow(drivetrain.follower, toLaunchLeft()),

                //Check to see if left hive is up, assume it is up after 8 seconds, launch balls and drop wedge
                race(
                        vision.checkIfLeftHiveUp(),
                        waitMs(3000)
                ),
                instant(flowerWedge::down),
                intake.launchBalls(4,1500),

                // Drive to left flower, load, drive back to launch position
                follow(drivetrain.follower, toLoadLeftFlower()),
                parallel(
                        follow(drivetrain.follower, loadLeftFlower()),
                        intake.intakeBalls(4,500)),
                follow(drivetrain.follower, toLaunchLeft2()),

                // Flower wedge back up while launching balls
                instant(flowerWedge::up),
                intake.launchBalls(4,1500),

                // Drive to center flower while lowering wedge, load, drive back to right launch position
                parallel(
                        follow(drivetrain.follower, toLoadCenterFlower()),
                        instant(flowerWedge::down)
                ),
                parallel(
                        follow(drivetrain.follower, loadCenterFlower()),
                        intake.intakeBalls(4,500)),

                follow(drivetrain.follower, toLaunchRight()),
                instant(flowerWedge::up),

                //Check to see if right hive is up, assume it is up after 8 seconds, launch balls and drop wedge
                race(
                        vision.checkIfRightHiveUp(),
                        waitMs(3000)
                ),
                intake.launchBalls(4,1500),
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
                                        initialRoutine
                ),
                        say("parking"),
                dynamicParkPath //Ditches to park via path dependent on where it is currently located
        ));

    }

    @Override
    public void init() {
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
        });


    }

    private Command say(String something) {
        return instant(() -> telemetry.speak(something));
    }
}
