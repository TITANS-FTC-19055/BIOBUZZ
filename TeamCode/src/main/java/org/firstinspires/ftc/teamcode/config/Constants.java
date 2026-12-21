package org.firstinspires.ftc.teamcode.config;

import com.pedropathing.math.Pose;

public class Constants {
    public static final Pose LEFT_CELL = new Pose(84.0, 60.0);
    public static final Pose RIGHT_CELL = new Pose(84.0, 84.0);

    public enum Cell {
        LEFT(LEFT_CELL), RIGHT(RIGHT_CELL);

        public final Pose pose;
        Cell(Pose pose) {
            this.pose = pose;
        }
    }

    public enum Alliance{
        RED, BLUE;
    }

    public static final double ROBOT_WIDTH_CM = 34.0;
    public static final double ROBOT_LENGTH_CM = 41.0;
    public static final double ROBOT_WIDTH_IN = 13.3858;
    public static final double ROBOT_LENGTH_IN = 16.1417;
    public static final double FIELD_SIZE_IN = 144.0;

}
