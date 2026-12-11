package org.firstinspires.ftc.teamcode.controllers;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.util.ActiveHive;

import smile.interpolation.BilinearInterpolation;
import smile.interpolation.Interpolation2D;

public class Interpolation {

    private static final Interpolation2D flywheelVelocity = new BilinearInterpolation( //77.5 angle, 2 90mm flywheels
            new double[]{24, 58, 92}, // x position
            new double[]{14, 24},         // y position
            new double[][]{                // velocities at each point, TUNE BEFORE USE!
                    {1320, 1280},          // (x1, y1), (x1, y2)
                    {1300, 1260},          // (x2, y1), (x2, y2)
                    {1320, 1280},          // (x3, y1), (x3, y2)
            });

    /** Returns the interpolation value for the current location, corrected for side of the field */
    private static double interpolate(Interpolation2D interpolation, Pose pose) {
        double newPoseX = pose.x();;
        double newPoseY;
        if (pose.y() > 141.5/2) { // if on the left side of the field
            newPoseY = 141.5 - pose.y(); // flip the y value to be on the right side of the field
        } else { newPoseY = pose.y(); }
        return interpolation.interpolate(newPoseX, newPoseY);
    }

    /** Returns the flywheel velocity at the given pose */
    public static double getFlywheelVelocity(Pose pose) {
        return interpolate(flywheelVelocity, pose);
    }

    /** Returns the absolute heading (radians) to the nearest Hive.  */
    public static double getAngleToNearestHive(Pose currentPosition) { //Angle to closet Hive in Radians
        Pose target;
        if (currentPosition.y() < 70.75) {
            target = ActiveHive.RIGHT.goal;
        } else {
            target = ActiveHive.LEFT.goal;
        }

        // Add 180 because we want the back of the robot to aim at the goal!
        double angle = Math.atan2(target.y() - currentPosition.y(), target.x() - currentPosition.x()) + Math.toRadians(180);
        return angleWrap(angle);
    }

    /** Returns the absolute heading (degrees) to the nearest Hive. For aiming in auto coordinates */
    public static double getAngleToNearestHive(double x, double y) { //Angle to closet Hive in Degrees
        Pose target;
        if (y < 70.75) {
            target = ActiveHive.RIGHT.goal;
        } else {
            target = ActiveHive.LEFT.goal;
        }

        // Add 180 because we want the back of the robot to aim at the goal!
        double angle = Math.atan2(target.y() - y, target.x() - x) + Math.toRadians(180); //in Radians
        return Math.toDegrees(angleWrap(angle)); //convert to degrees before sending
    }

    /** Helper to wrap angles to [-PI, PI] */
    public static double angleWrap(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle; }

    /// For Smoothing drive inputs -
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
}
