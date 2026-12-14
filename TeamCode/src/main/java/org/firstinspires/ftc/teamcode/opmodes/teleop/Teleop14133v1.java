package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.controllers.ShootingController;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.util.RobotConstants;
import org.firstinspires.ftc.teamcode.util.RobotOpMode;
import org.firstinspires.ftc.teamcode.util.RumblePatterns;

@TeleOp
public class Teleop14133v1 extends RobotOpMode {
    private ShootingController shootingController;
    ElapsedTime endGameTimer = new ElapsedTime();
    boolean endGameSignaled = false;

    @Override
    public void init() {
        RobotConstants.isAuto = false;
        super.init(); //calls all init() methods in RobotOpMode

        drivetrain.follower.setPose(RobotConstants.currentPose);
        vision.close(); //turns off Vision, frees up CPU
        shootingController = new ShootingController(context, flywheel);

    }

    @Override
    public void start() {
    endGameTimer.reset();
    }

    @Override
    public void loop() {
        wrapLoop(() -> {

            /** GAMEPAD 1 COMMANDS */

            // Gamepad 1 - Right Bumper to launch 4. Will rumble if not in a shootable zone, and NOT shoot
            if (gamepad1.right_bumper) {
                if (!drivetrain.inShootableZone()) {
                    RumblePatterns.playJamWarning(gamepad1);
                    leds.signalNotShootableZone().schedule();
                }
                else intake.launchFullIntake().schedule();
            }

            if (gamepad1.rightBumperWasReleased() || gamepad2.rightBumperWasReleased()) {
                intake.off().schedule();
            }

            // Gamepad2 - Right Bumper to Launch 4-  OVERRIDE - Will rumble gamepad1, but still shoot
            if (gamepad2.right_bumper) {
                if (!drivetrain.inShootableZone()) {
                    RumblePatterns.playJamWarning(gamepad1);
                    leds.signalNotShootableZone().schedule();
                }
                intake.launchFullIntake().schedule();
            }

            // Gamepad 2 Right Trigger to launch 1.
            if (gamepad2.rightTriggerWasPressed()) { // OVERRIDE - Will rumble gamepad1, but still shoot
                if (!drivetrain.inShootableZone()) {
                    RumblePatterns.playJamWarning(gamepad1);
                    leds.signalNotShootableZone().schedule();
                }
                intake.launchBalls(1, 1000).schedule();
            }

            // Left Bumper to toggle intake on/off
            if (gamepad1.leftBumperWasPressed()|| gamepad2.leftBumperWasPressed()) intake.toggleIntake().schedule();

            // Left trigger to reverse intake
            if (gamepad1.left_trigger_pressed || gamepad2.left_trigger_pressed) intake.reverse().schedule();

            if (gamepad1.leftTriggerWasReleased() || gamepad2.leftTriggerWasReleased()) intake.off().schedule();

            // Auto aim unlocks if the right stick is moved
            if (Math.abs(gamepad1.right_stick_x) >= 0.1) drivetrain.unlockAutoAim();

            // A to lock auto aim on the nearest Hive
            if (gamepad1.a) drivetrain.lockAutoAim();

            // Y to Reset Odometry, back into wall at Center
            if (gamepad1.yWasPressed()){
                Pose centerPose = new Pose(RobotConstants.BACK_OFFSET, 141.5/2, Math.toRadians(0));
                drivetrain.resetPose(centerPose);
            }

            /** GAMEPAD 2 COMMANDS */

            // X Toggles flywheel on and off
            if (gamepad2.xWasPressed()) flywheel.toggle(); //doesn't need to be scheduled because it directly updates a state

            //gamepad 2 Y to increase flywheel speed
            if (gamepad2.yWasPressed()) 
                flywheel.setManualAdjust(10);

            //gamepad 2 A to decrease flywheel speed
            if (gamepad2.aWasPressed())
                flywheel.setManualAdjust(-10);

            //gamepad 2 B to reset manual adjustment on flywheel
            if (gamepad2.bWasPressed())
                flywheel.zeroManualAdjust();

            //gamepad 2 dpad down to put down or up the flower wedge
            if (gamepad2.dpadDownWasPressed())
                flowerWedge.toggle();

            //gamepad 2 dpad left to toggle Alliance
            if (gamepad2.dpadLeftWasPressed())
                leds.allianceToggle().schedule();

            //gamepad 2 dpad right to zero ball count
            if (gamepad2.dpadRightWasPressed())
                RobotConstants.clearBallCount();


            /** TIMER OR BOOLEAN COMMANDS */

            if (flywheel.wasShotFiredThisLoop()) {
                leds.signalShotFired().schedule();
            }

            if (endGameTimer.seconds() > 114 && !endGameSignaled) { //120 seconds in a teleop
                leds.signalEndgame().schedule();
                RumblePatterns.playEndgameWarning(gamepad1);
                endGameSignaled = true;
            }

            // to pass to LEDs to signal when ready to launch
            if (drivetrain.inShootableZone() && drivetrain.autoAimIsOn()){
                RobotConstants.readyToLaunch = true;
            } else {
                RobotConstants.readyToLaunch = false;
            }


            // If Intake is on and there are 4 balls, turns off intake automatically.
            // Uncomment once ball counter is reliable!!!
            // intake.teleopIntakeBallCheck();

            /** GAMEPAD 1 DRIVING COMMANDS */

            if (gamepad1.right_trigger > 0.3) { //gamepad 1 right trigger for turtle
                drivetrain.speedScalar = 0.4;
            } else {drivetrain.speedScalar = 1.0;} //regular speed mode

            // Run field centric drive - check to see if AutoHold is activated
            drivetrain.fieldCentricDriveSmoothed(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x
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
