package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

public enum ActiveHive {

    RIGHT(new Pose(RobotConstants.HIVE_X, RobotConstants.HIVE_Y)),
    LEFT(new Pose(RobotConstants.HIVE_X, 141.5 - RobotConstants.HIVE_Y )),
    TRANSITIONING(null),
    UNKNOWN(null);

    public static ActiveHive current = ActiveHive.RIGHT;
    public final Pose goal;

    ActiveHive(Pose goal) {
        this.goal = goal;
    }
}
