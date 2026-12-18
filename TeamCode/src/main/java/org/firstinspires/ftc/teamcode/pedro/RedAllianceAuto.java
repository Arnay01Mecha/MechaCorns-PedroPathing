
package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;

@Autonomous(name = "Red Alliance Auto", group = "Competition")
public class RedAllianceAuto extends LinearOpMode {

    private Follower follower;
    private RedAlliancePaths paths;

    @Override
    public void runOpMode() {

        paths = new RedAlliancePaths();
        follower = Constants.create(hardwareMap);

        follower.setPose(paths.startPose());

        telemetry.addLine("Red Alliance Auto Initialized");
        telemetry.addLine("BOIBUZZ - 12 Paths");
        telemetry.addLine("Waiting for START");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            follower.stop();
            follower.update();
            return;
        }

        try {

            // PATH 1
            pauseThreeSeconds();
            runPath(paths.path1());

            // PATH 2
            runPath(paths.path2());

            // PATH 3
            runPath(paths.path3());

            // PATH 4
            runPath(paths.path4());

            // PATH 5
            runPath(paths.path5());

            // PATH 6
            runPath(paths.path6());
            pauseThreeSeconds();

            // PATH 7
            runPath(paths.path7());

            // PATH 8
            runPath(paths.path8());

            // PATH 9
            runPath(paths.path9());

            // PATH 10
            runPath(paths.path10());

            // PATH 11
            runPath(paths.path11());
            pauseThreeSeconds();

            // PATH 12
            runPath(paths.path12());

        } finally {
            follower.stop();
            follower.update();
        }
    }

    private void runPath(Path path) {

        follower.follow(path);

        while (opModeIsActive() && follower.isBusy()) {

            follower.update();

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData(
                    "Heading",
                    Math.toDegrees(follower.pose().heading())
            );
            telemetry.addData("Path Busy", follower.isBusy());

            telemetry.update();
            idle();
        }
    }

    private void pauseThreeSeconds() {

        long pauseStart = System.nanoTime();

        while (
                opModeIsActive() &&
                        System.nanoTime() - pauseStart < 3_000_000_000L
        ) {
            follower.update();
            idle();
        }
    }
}
