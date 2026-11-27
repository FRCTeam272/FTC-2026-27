package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.controllers.ShootingController;
import org.firstinspires.ftc.teamcode.util.RobotOpMode;

@TeleOp
public class Teleop14133v1 extends RobotOpMode {
    private ShootingController shootingController;

    @Override
    public void init() {
        super.init(); //calls all init() methods in RobotOpMode

        drivetrain.usePreviousStartingPose();
        //vision.close(); //turns off Vision, frees up CPU
        shootingController = new ShootingController(context, flywheel);
    }

    @Override
    public void start() {

    }

    @Override
    public void loop() {
        wrapLoop(() -> {

            // Right Bumper to launch
            //if (gamepad1.rightBumperWasPressed()) intake.launch3().schedule();

            // Dpad up to toggle intake
            //if (gamepad2.dpad_upWasPressed()) intake.toggleIntake().schedule();

            // X Toggles flywheel on and off
            if (gamepad1.xWasPressed()) flywheel.toggle(); //doesn't need to be scheduled because it directly updates a state

            // Auto aim unlocks if the right stick is moved
            if (Math.abs(gamepad1.right_stick_x) >= 0.1) drivetrain.unlockAutoAim();

            // A to lock auto aim on the nearest Hive
            if (gamepad1.a) drivetrain.lockAutoAim();

            // Y to Reset Odometry, intake face in at right corner
            if (gamepad1.y) drivetrain.follower.setPose(new Pose(8, 8, Math.toRadians(180)));

            //gamepad 2 right bumper to launch only one ball

            //gamepad 2 Y to increase launcher speed
            if (gamepad2.yWasPressed()) 
                flywheel.setManualAdjust(25);

            //gamepad 2 A to decrease launcher speed
            if (gamepad2.aWasPressed())
                flywheel.setManualAdjust(-25);

            //gamepad 2 B to reset manual adjustment
            if (gamepad2.bWasPressed())
                flywheel.zeroManualAdjust();

            //gamepad 2 dpad down to put down or up the flower wedge

            //gamepad 1 left stick to move the robot

            //gamepad 1 right stick to rotate the robot

            //gamepad 1 left bumper for turbo

            //gamepad 1 right bumper for turtle



            // Run field centric drive - check to see if AutoHold is activated
            drivetrain.fieldCentricDrive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    gamepad1.right_stick_x
            );

            // Controls flywheel speed, eventually hood/turret based on field location and movement speed for SOTM
            shootingController.prepareForLocation(
                    drivetrain.follower.pose(),
                    drivetrain.follower.velocity().toVector(),
                    drivetrain.follower.velocity().omega
            );

        });
        }
}
