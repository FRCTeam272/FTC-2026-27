package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotOpMode;

@Utility
public class FeedandLaunch extends RobotOpMode {


    @Override
    public void init() {
        super.init(); //calls all init() methods in RobotOpMode

        drivetrain.follower.setPose(RobotConstants.currentPose);
//        drivetrain.close();
        vision.close(); //turns off Vision, frees up CPU

    }

    @Override
    public void start() {
        flywheel.setTarget(1000);
    }

    @Override
    public void loop() {
        wrapLoop(() -> {

            // Right Bumper to toggle feed mode
            if (gamepad1.rightBumperWasPressed()) intake.toggleLaunch().schedule();

            // X Toggles flywheel on and off
            if (gamepad1.xWasPressed()) flywheel.toggle();

            // Set target RPM up by 10
            if (gamepad1.dpadUpWasReleased()) flywheel.setTarget(flywheel.getTarget() + 10);

            // Set target RPM up by 10
            if (gamepad1.dpadDownWasReleased()) flywheel.setTarget(flywheel.getTarget() - 10);

            if (flywheel.wasShotFiredThisLoop()) {
                leds.signalShotFired().schedule();
            }

            context.telemetry.addData("Flywheel/velocity", flywheel.getVelocity());
            context.telemetry.addData("Flywheel/target", flywheel.getTarget());


        });
        }
}
