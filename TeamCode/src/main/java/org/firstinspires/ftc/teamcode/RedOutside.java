
package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Red Outside - Shoot", group = "Autonomous")

public class RedOutside extends LinearOpMode {

    private Follower follower;

    private DcMotorEx shooter;
    private DcMotorEx intake;
    private Servo ramp;

    private final double SHOOTER_VELOCITY = 1200;
    private final double INTAKE_VELOCITY = 800;

    private final double RAMP_DOWN = 0.22;
    private final double RAMP_UP = 0.45;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start =
            poseFactory.of(59.8983, 129.9559, 270);

    private final Pose point1 =
            poseFactory.of(48.648, 12.9877, 270);

    private final Pose point1Control1 =
            poseFactory.of(0, 75.9907, 0);

    private final Pose point2Start =
            poseFactory.of(48.648, 12.9877, 90);

    private final Pose point2 =
            poseFactory.of(59.1935, 132.4295, 90);

    private final Pose point2Control1 =
            poseFactory.of(65.7108, 19.9551, 0);

    private final Pose point3 =
            poseFactory.of(12.3628, 123.8293, 156.3262);

    private final Pose point3Control1 =
            poseFactory.of(66.9202, 99.91, 0);


    // Mechanism controls

    private void startIntake() {
        intake.setVelocity(INTAKE_VELOCITY);
    }

    private void startShooter() {
        shooter.setVelocity(SHOOTER_VELOCITY);
    }

    private void stopMechanisms() {
        shooter.setVelocity(0);
        intake.setVelocity(0);
        ramp.setPosition(RAMP_DOWN);
    }


    // Autonomous routine

    public Command autoRoutine() {

        return sequential(

                // Start intake immediately
                instant(() -> startIntake()),

                // Drive to Point 1
                follow(follower, path1()),

                // Stop at Point 1 and spin up shooter
                instant(() -> startShooter()),
                waitMs(7000),

                // Drive to Point 2
                follow(follower, path2()),

                // Raise ramp and shoot for 6 seconds
                instant(() -> ramp.setPosition(RAMP_UP)),
                waitMs(6000),

                // Stop mechanisms
                instant(() -> stopMechanisms()),

                // Continue along final path
                follow(follower, path3())

        );
    }


    @Override
    public void runOpMode() {

        Scheduler.reset();

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        ramp = hardwareMap.get(Servo.class, "ramp");

        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        intake.setDirection(DcMotorEx.Direction.FORWARD);

        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        shooter.setVelocity(0);
        intake.setVelocity(0);
        ramp.setPosition(RAMP_DOWN);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.addLine("Red Outside Autonomous Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        schedule(autoRoutine());

        while (opModeIsActive()) {

            follower.update();
            Scheduler.execute();

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData(
                        "Distance Remaining",
                        follower.distanceToEndpoint()
                );
                telemetry.addData("Path Number", follower.pathIndex());
            }

            telemetry.update();
        }

        stopMechanisms();
    }


    // Paths

    public Path path1() {
        return Paths.curve(start, point1Control1, point1)
                .linear(start, point1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2)
                .linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3)
                .tangent();
    }
}
