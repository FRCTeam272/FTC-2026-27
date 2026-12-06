package org.firstinspires.ftc.teamcode.opmodes.localizers;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.util.RobotConstants;


@Autonomous
public class RightAutoStartLocalizer extends LinearOpMode {
    @Override
    public void runOpMode() {
        RobotConstants.currentPose = new Pose(47.59 + RobotConstants.SIDE_OFFSET, RobotConstants.FRONT_OFFSET, Math.toRadians(270));

        telemetry.addData("Status", "Current pose initialized");
        telemetry.addData("Pose", RobotConstants.currentPose);
        telemetry.update();

        waitForStart();

        requestOpModeStop();
    }
}
