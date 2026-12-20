package org.firstinspires.ftc.teamcode.hardware;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

// Length 17.5 6.89
// Width 16.5 6.496
public class OpModeStorage {
    static PoseFactory factory = PoseFactory.degrees();
    public static Pose autoEndPose = factory.of((142 - 3.251203401820866), (142.0 - 2.313452592984898), 180.0);
}
