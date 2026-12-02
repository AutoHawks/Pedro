package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.subsystems.PedroDriveSubsystem;

@Autonomous(name = "finalPedroBot2", group = "Autonomous")
public class finalPedroBot2 extends LinearOpMode {

    private PedroDriveSubsystem drive;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.9275, 13.6697, -90);
    private final Pose point1 = poseFactory.of(59.1123, 34.6486, -90.5045);
    private final Pose point2 = poseFactory.of(34.2199, 34.5525, 0.2212);
    private final Pose point3 = poseFactory.of(33.8359, 94.6822, -89.6341);
    private final Pose point4 = poseFactory.of(12.4569, 95.1127, -1.1537);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(drive.follower(), path1()),
                follow(drive.follower(), path2()),
                follow(drive.follower(), path3()),
                follow(drive.follower(), path4())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        drive = PedroDriveSubsystem.secondary(hardwareMap);
        drive.setPose(start);
        drive.update();

        waitForStart();
        if (isStopRequested()) {
            return;
        }
        schedule(autoRoutine());

        while (opModeIsActive()) {
            drive.update();
            Scheduler.execute();

            telemetry.addData("x", drive.pose().x());
            telemetry.addData("y", drive.pose().y());
            telemetry.addData("heading", drive.pose().heading());

            if (drive.hasCurrentPath()) {
                telemetry.addData("Current path distance remaining", drive.distanceToEndpoint());
                telemetry.addData("Path number", drive.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, point1).reverseTangent();
    }

    public Path path2() {
        return Paths.line(point1, point2).reverseTangent();
    }

    public Path path3() {
        return Paths.line(point2, point3).reverseTangent();
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }
}
