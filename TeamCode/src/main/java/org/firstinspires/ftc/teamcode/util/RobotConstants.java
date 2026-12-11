package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

public class RobotConstants {
    /** Wheelbase Constants from center of wheeled chassis */
    public static double BACK_OFFSET = 5.625; // Offset from back of robot to center of wheelbase 5 5/8"
    public static double FRONT_OFFSET = 9.625; // Offset from front bumper to center of wheelbase 9 5/8"
    public static double  SIDE_OFFSET = 11.625 / 2; // Offset from side rails to center of wheelbase 11 5/8"
    public static double SIDE_BUMPER_OFFSET = 12.283 / 2; // Offset from side of front metal bumper to center of wheelbase

    public static double FLOWER_WEDGE_OFFSET = 13.375; // Offset from front of flower wedge to center of wheelbase 13 3/8"

    public static double ROTATION_OFFSET = Math.hypot(SIDE_BUMPER_OFFSET, FRONT_OFFSET) + 0.25; // Clearance required from wall to rotate robot, plus 1/4"


    /** HIVE TARGET */

    public static double HIVE_X = 58; // Distance from wall to hive target
    public static double HIVE_Y = 55; // Distance from wall to hive target - adjust as needed


    /** Autonomous Storage */

    public static Alliance currentAlliance = Alliance.RED;

    // default pose to avoid null errors
    public static Pose currentPose = new Pose(0, 0, 0);

    public static Boolean isAuto = true; //true for autonomous, false for teleop

    public static boolean readyToLaunch = false;

    public static double ballsLoaded = 0;

    public static double ballsLaunched = 0;

    public static int ballCount() {
        return (int) (ballsLoaded - ballsLaunched);
    }

    public static void clearBallCount() {
        ballsLoaded = 0;
        ballsLaunched = 0;
    }




}
