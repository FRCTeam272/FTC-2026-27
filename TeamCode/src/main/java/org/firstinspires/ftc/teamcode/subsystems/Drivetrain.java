package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;

import static java.lang.Thread.sleep;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.teamcode.controllers.Interpolation;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.ActiveHive;
import org.firstinspires.ftc.teamcode.util.Context;
import org.firstinspires.ftc.teamcode.util.RobotConstants;

@Config
public final class Drivetrain implements AutoCloseable {
    public final Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private final Context context;
    public double speedScalar = 1;
    private PIDController headingController;
    private boolean lockAutoAim = false;

    public Drivetrain(Context context) {
        this.context = context;

        follower = Constants.create(context.hardwareMap);
        pinpoint = context.hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        headingController = new PIDController(1.5, 0, 0.1);
    }

    public void getPinpointStatus() {
        pinpoint.update();
        context.telemetry.addData("Pinpoint Status", pinpoint.getDeviceStatus());
    }

    public void recalibratePinpoint() {
        if (RobotConstants.isAuto) {
            // 1. Grab the Pinpoint using the exact name from your Constants/Robot Config
            // pinpoint = context.hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

            // 2. Resets the robot's estimated position (X, Y, and Heading) to 0 and recalibrates the IMU's zero offset.
            // Use this at the start of Autonomous.
            pinpoint.resetPosAndIMU();

            // 3. Wait ~300ms for calibration to finish before moving any servos or motors
            try {
                sleep(300);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
    }

    public boolean autoAimIsOn() {
        return lockAutoAim;
    }
    public void lockAutoAim() {
        lockAutoAim = true;
    }

    public void unlockAutoAim() {
        lockAutoAim = false;
    }

    public Boolean inShootableZone() {
        // Returns true if the robot is in front of a hive, but no closer than 32" to center
        Pose currentPose = follower.pose();
        boolean isLeft = currentPose.y() >= 70.75;
        Pose targetHive = isLeft ? ActiveHive.LEFT.goal : ActiveHive.RIGHT.goal;
        double distance = Math.hypot(targetHive.x() - currentPose.x(), targetHive.y() - currentPose.y());

        // For the left goal, currentPose.y() is >= targetHive.y(); for the right goal, <= targetHive.y()
        boolean yInFront = isLeft ? (currentPose.y() >= targetHive.y()) : (currentPose.y() <= targetHive.y());

        return distance >= 32.0 && distance <= 90.0 && currentPose.x() > 20.0 && currentPose.x() < 96.0 && yInFront;
    }

    // Resets both odometry pose and the driveOrHold pose to desired pose, so the robot can be picked up and moved to the reset position
    public void resetPose(Pose pose) {
        follower.setPose(pose);
        follower.hold(pose);
    }

    /// For Smoothing drive inputs - Try starting with 2.2 for forward/strafe, 1.5 for turn
    /// If p is very small (0.01), output is identical to input. Standard, unadultered joystick response
    ///
    /// If p is Moderate (2.0-3.0) Pushing the stick halfway (0.5) only outputs about 0.2 to 0.27 power.
    ///     Smooth: Great for slow, precise strafing and aligning, while still hitting 100% power at full stick.
    ///
    /// If p is Large (5.0+) Most of the joystick's travel produces very low motor power, ramping up sharply only at the very edge.
    ///     Ultra-fine: Very slow creeping movements for almost the entire stick range, with a sudden burst at the end.
    public static double smooth(double input, double p)
    {
        return Math.signum(input)*
                (Math.expm1(p*Math.abs(input))/Math.expm1(p));
    }

   // Field Centric Manual Drive for use in Teleop
    public void fieldCentricDrive(double forward, double lateral, double turn) {
        forward = forward * speedScalar;
        lateral = lateral * speedScalar;
        turn = turn * speedScalar;

        //Autoaim for a fixed launcher facing 0 degrees on robot, (180 degrees launcher is corrected in interpolation)
        if (lockAutoAim) {
            //write autoaim logic modifying rotate
            double targetHeading = Interpolation.getAngleToNearestHive(follower.pose());
            double currentHeading = follower.pose().heading();

            // Replace robot heading command directly with the needed rotation
            // Determine shortest rotation direction
            double headingError = Interpolation.angleWrap(targetHeading - currentHeading);

            // Turn in that direction at a fixed rate (scaled by error)
            turn = Math.copySign(Math.min(Math.abs(headingError) / Math.PI, 1.0), headingError);

            context.telemetry.addData("Drivetrain AutoAim turn power", turn);
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                forward,
                lateral,
                turn,
                follower.pose().heading()
        );

        /** Use one or the other */
        //follower.manual(powers);                     // does not hold position when driver input stops
        ManualDrive.driveOrHold(follower, powers); //automatically holds position when driver input stops
    }

    // Field Centric Manual Drive for use in Teleop
    // Refer to smooth method for definition of p
    public void fieldCentricDriveSmoothed(double forward, double lateral, double turn) {
        forward = smooth(forward, 2.2) * speedScalar;
        lateral = smooth(lateral, 2.2) * speedScalar;
        turn = smooth(turn*0.7, 1.5) * speedScalar;

        //Autoaim for a fixed launcher facing 0 degrees on robot, (180 degrees launcher is corrected in Interpolation)
        if (lockAutoAim) {
            //write autoaim logic modifying rotate
            double targetHeading = Interpolation.getAngleToNearestHive(follower.pose());
            double currentHeading = follower.pose().heading();

            // Replace robot heading command directly with the needed rotation
            // Determine shortest rotation direction
            double headingError = Interpolation.angleWrap(targetHeading - currentHeading);

            // Turn in that direction at a fixed rate (scaled by error)
            turn = headingController.calculate(targetHeading, headingError);

            context.telemetry.addData("Drivetrain AutoAim turn power", turn);
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                forward,
                lateral,
                turn,
                follower.pose().heading()
        );

        /** Use one or the other */
        //follower.manual(powers);                     // does not hold position when driver input stops
        ManualDrive.driveOrHold(follower, powers); //automatically holds position when driver input stops
    }

    public void update() {
        follower.update();
    }

    public Command periodic() {
        return infinite(() -> {
            RobotConstants.currentPose = follower.pose();

            context.addPose("Drivetrain/current", follower.pose());
            context.telemetry.addData("Drivetrain/current degrees ", follower.pose().x() + ", " + follower.pose().y() + ", " + Math.toDegrees(follower.pose().heading()));
            context.telemetry.addData("Drivetrain AutoAim locked", lockAutoAim);
        });
    }

    @Override
    public void close() {
        follower.stop();
    }
}
