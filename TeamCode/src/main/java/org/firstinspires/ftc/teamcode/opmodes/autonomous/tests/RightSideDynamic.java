package org.firstinspires.ftc.teamcode.opmodes.autonomous.tests;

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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotOpMode;
@Disabled
@Autonomous
public class RightSideDynamic extends RobotOpMode {
    private ElapsedTime autoTimer = new ElapsedTime();

    private final PoseFactory poseFactory = PoseFactory.degrees(); // to work in degrees!

    private final Pose startRight = poseFactory.of(47.59 + RobotConstants.SIDE_OFFSET, RobotConstants.FRONT_OFFSET, 270);
    private final Pose toLaunchPreload = poseFactory.of(58, RobotConstants.FRONT_OFFSET, 270);
    private final Pose toLoadWall = poseFactory.of(24, RobotConstants.SIDE_BUMPER_OFFSET, 180);
    private final Pose toLoadWallControl1 = poseFactory.of(40, 26, 180);
    private final Pose loadWall = poseFactory.of(RobotConstants.FRONT_OFFSET, RobotConstants.SIDE_BUMPER_OFFSET, 180);
    private final Pose toLaunchRight = poseFactory.of(58, RobotConstants.FRONT_OFFSET + 6, 270);
    private final Pose toLoadCenterFlower = poseFactory.of(28.75, 46, 180);
    private final Pose loadCenterFlower = poseFactory.of(RobotConstants.FLOWER_WEDGE_OFFSET + 3, 46, 180);
    private final Pose turnAround = poseFactory.of(58, 26, 180);
    private final Pose toLaunchLeft = poseFactory.of(58, 118, 90);
    private final Pose toPark = poseFactory.of(6 + RobotConstants.FRONT_OFFSET, 93, 180);


    /** INITIAL ROUTINE */
    public Path toLaunchPreload() {
        return line(startRight, toLaunchPreload).constant(toLaunchPreload);
    }

    public Path toLoadWall() {
        return Paths.curve(toLaunchPreload, toLoadWallControl1, toLoadWall).linear(toLaunchPreload, toLoadWall);
    }

    public Path loadWall() {
        return Paths.line(toLoadWall, loadWall).constant(loadWall);
    }

    public Path toLaunchRight1() {
        return Paths.line(loadWall, toLaunchRight).linear(toLoadWall, toLaunchRight);
    }

    /** PARTNER FLIPPED IT */
    public Path toLoadCenterFlowerPFI() {
        return Paths.line(toLaunchRight, toLoadCenterFlower).linear(toLaunchRight, toLoadCenterFlower);
    }

    public Path loadCenterFlower() {
        return Paths.line(toLoadCenterFlower, loadCenterFlower).constant(loadCenterFlower);
    }

    public Path backAwayFromFlower() {
        return Paths.line(loadCenterFlower, toLoadCenterFlower).constant(toLoadCenterFlower);
    }

    public Path toLaunchRight2() {
        return Paths.line(toLoadCenterFlower, toLaunchRight).linear(toLoadCenterFlower, toLaunchRight);
    }

    /** GOING IT ALONE */
    public Path toTurnAround() {
        return Paths.line(toLaunchRight, turnAround).linear(toLaunchRight, turnAround);
    }

    public Path toLaunchLeft1() {
        return Paths.line(turnAround, toLaunchLeft).constant(toLaunchLeft);
    }




// /*
    Command autoRoutine() {

        Command initialRoutine = sequential(
                //Turn on Flywheel, wait until it's at speed, launch preload
                instant(flywheel::on),
                follow(drivetrain.follower, toLaunchPreload()),
                waitUntil(flywheel::atTarget),
                intake.launchBalls(4,2500),

                //Drive to garden, load from wall, then return to launch position
                follow(drivetrain.follower, toLoadWall()),
                parallel(

                        follow(drivetrain.follower, loadWall()),
                        intake.intakeBalls(4,2500)),
                follow(drivetrain.follower, toLaunchRight1()),

                //Check to see if right hive is up, give up after 8 seconds
                race(
                        vision.checkIfRightHiveUp(),
                        waitMs(8000)
                )

        );
        // Success! Partner flipped the hive, launch balls from garden
        Command partnerFlippedIt = sequential(
                intake.launchBalls(4,2500),

                // go to center Flower, flip down wedge, intake from flower
                follow(drivetrain.follower, toLoadCenterFlowerPFI()),
                instant(flowerWedge::down),
                parallel(
                    follow(drivetrain.follower, loadCenterFlower()),
                        intake.intakeBalls(4,2500)),

                // back away from flower, raise wedge, go back to launch position
                follow(drivetrain.follower, backAwayFromFlower()),
                parallel(
                        instant(flowerWedge::up),
                        follow(drivetrain.follower, toLaunchRight2())
                ),
                intake.launchBalls(4,2500)
        ); // All easy pollen is launched, done with routine, go park

        // Looks like partner didn't flip the hive, gotta go it alone
        Command goingItAlone = sequential(
                follow(drivetrain.follower, toTurnAround()),
                follow(drivetrain.follower, toLaunchLeft1()),
                intake.launchBalls(4,2500),
                waitMs(1500)
                //Wait a couple seconds to give hive time to transition
//                conditional(
//                        vision::leftHiveIsUp,
//                        needToSendMoreBalls,
//                        goAddSomeToRightHIve
//                )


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

                    Path toParkDynamic = curve(now, dynamicParkControl, toPark).linear(now, toPark);
                    return follow(drivetrain.follower, toParkDynamic);
                })

        );

        return sequential(
                instant(autoTimer::reset),
                race(
                        waitMs(25000),
                                sequential(
                                        initialRoutine,
                                        conditional(
                                                vision::rightHiveIsUp,
                                                partnerFlippedIt,
                                                goingItAlone
                                        )

                ),

                dynamicParkPath //Ditches to park via path dependent on where it is currently located
        ));

    }

    @Override
    public void init() {
        super.init();

        drivetrain.follower.setPose(startRight);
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

            // add your other methods needed in the loop here
        });


    }

    private Command say(String something) {
        return instant(() -> telemetry.speak(something));
    }
}
