package org.firstinspires.ftc.teamcode.hardware;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

public class OpModeStorage {
    static PoseFactory factory = PoseFactory.degrees();
    public static Pose autoEndPose = factory.of(144.0 - 6.496063, 6.299213, 180);
}
