package org.firstinspires.ftc.teamcode.opmodes.localizers;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.util.RobotConstants;


@Autonomous
public class RightAutoStartLocalizer extends LinearOpMode {
    @Override
    public void runOpMode() {
        RobotConstants.currentPose = (new Pose(47.59 + RobotConstants.SIDE_OFFSET, RobotConstants.FRONT_OFFSET, 270));
    }
}
