package org.firstinspires.ftc.teamcode.opmodes.autonomous.tests;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotOpMode;

@Autonomous
public class DynamicParkTest extends RobotOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPose = poseFactory.of(47.59 + RobotConstants.SIDE_OFFSET, RobotConstants.FRONT_OFFSET, 270);
    private final Pose toPark = poseFactory.of(6 + RobotConstants.FRONT_OFFSET, 93, 180);

    @Override
    public void init() {
        super.init();
        drivetrain.follower.setPose(startPose);
        drivetrain.follower.update();
    }

    Command dynamicParkPath() {
        return sequential(
                lazy(() -> {
                    Pose now = drivetrain.follower.pose();
                    Pose dynamicParkControl = new Pose(0, 0, 0);

                    if (now.y() <= 40) {
                        // in right half of field, use a wide path through x=15, y=35
                        dynamicParkControl = new Pose(15, 35, now.heading());
                    } else if (now.y() >= 100) {
                        // in left half of field, use a path through x=40, y=100
                        dynamicParkControl = new Pose(40, 100, now.heading());
                    } else {
                        if (now.x() <= 56) {
                            // next to hive, go to park via x=12, y=141.5/2
                            dynamicParkControl = new Pose(12, 141.5 / 2, now.heading());
                        } else {
                            // under hive, get out via x=70, y=130
                            dynamicParkControl = new Pose(70, 130, now.heading());
                        }
                    }

                    Path toParkDynamic = curve(now, dynamicParkControl, toPark).linear(now, toPark);
                    return follow(drivetrain.follower, toParkDynamic);
                })
        );
    }

    @Override
    public void start() {
        schedule(dynamicParkPath());
    }

    @Override
    public void loop() {
        wrapLoop(() -> {
            context.telemetry.addData("Follower mode", drivetrain.follower.isBusy());
            Pose current = drivetrain.follower.pose();
            context.telemetry.addData("Current X", current.x());
            context.telemetry.addData("Current Y", current.y());
        });
    }
}
