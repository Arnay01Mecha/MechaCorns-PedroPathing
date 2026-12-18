
package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class RedAlliancePaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(57.9781, 7.501, 90);

    private final Pose point1 = poseFactory.of(20.4825, 56.8514, 180);
    private final Pose point2 = poseFactory.of(0, 56.3534, 180);
    private final Pose point3 = poseFactory.of(2.62, 56.2636, 180);
    private final Pose point4 = poseFactory.of(0, 55.9453, 180);
    private final Pose point5 = poseFactory.of(13.8182, 56.3692, 180);

    private final Pose point6 = poseFactory.of(45.8544, 118.9967, 90);
    private final Pose point6Control1 = poseFactory.of(25.2084, 94.4896, 0);

    private final Pose point7 = poseFactory.of(46.68, 132.8837, 90);
    private final Pose point8 = poseFactory.of(46.68, 130.7504, 90);
    private final Pose point9 = poseFactory.of(46.68, 133.4875, 90);
    private final Pose point10 = poseFactory.of(46.68, 133.5388, 90);

    private final Pose point11 = poseFactory.of(35.1249, 113.8598, 5);
    private final Pose point12 = poseFactory.of(0, 108.6546, 0);

    public Pose startPose() {
        return start;
    }

    public Path path1() {
        return line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return line(point1, point2).constant(point2);
    }

    public Path path3() {
        return line(point2, point3).constant(point3);
    }

    public Path path4() {
        return line(point3, point4).constant(point4);
    }

    public Path path5() {
        return line(point4, point5).constant(point5);
    }

    public Path path6() {
        return curve(point5, point6Control1, point6)
                .linear(point5, point6);
    }

    public Path path7() {
        return line(point6, point7).constant(point7);
    }

    public Path path8() {
        return line(point7, point8).constant(point8);
    }

    public Path path9() {
        return line(point8, point9).constant(point9);
    }

    public Path path10() {
        return line(point9, point10).constant(point10);
    }

    public Path path11() {
        return line(point10, point11).linear(point10, point11);
    }

    public Path path12() {
        return line(point11, point12).linear(point11, point12);
    }
}
