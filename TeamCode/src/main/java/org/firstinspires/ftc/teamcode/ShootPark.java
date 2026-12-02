package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "ShootPark", group = "Autonomous")
public class ShootPark extends LinearOpMode {

    private Follower follower;

    private DcMotorEx shooter;
    private DcMotorEx intake;
    private Servo ramp;
    private Servo scoop;

    private final double SHOOTER_VELOCITY = 1200;
    private final double INTAKE_VELOCITY = 800;

    private final double RAMP_DOWN = 0.22;
    private final double RAMP_UP = 0.45;
    private final double SCOOP_UP = 0.2;



    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Starting and shooting position
    private final Pose start =
            poseFactory.of(59.1935, 132.4295, 90);

    // Final parking position
    private final Pose park =
            poseFactory.of(20.0, 123.8293, 156.3262);

    // Parking path control point
    private final Pose parkControl =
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

                // 0 seconds: Start intake immediately
                instant(() -> startIntake()),

                // Wait until 8 seconds
                waitMs(6000),

                // 8 seconds: Start shooter
                instant(() -> startShooter()),

                // Give shooter 2 seconds to spin up
                waitMs(7000),

                // 10 seconds: Raise ramp and shoot
                instant(() -> ramp.setPosition(RAMP_UP)),

                // Shoot for 6 seconds
                waitMs(6000),

                // 16 seconds: Stop all mechanisms
                instant(() -> stopMechanisms()),

                // Drive to parking position
                follow(follower, parkPath())

        );
    }


    @Override
    public void runOpMode() {

        Scheduler.reset();

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        ramp = hardwareMap.get(Servo.class, "ramp");
        scoop = hardwareMap.get(Servo.class, "scoop");

        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        intake.setDirection(DcMotorEx.Direction.FORWARD);

        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(100, 0, 0.01, 12)
        );

        shooter.setVelocity(0);
        intake.setVelocity(0);
        ramp.setPosition(RAMP_DOWN);

        // Raise scoop during initialization
        // Scoop remains up throughout autonomous
        scoop.setPosition(SCOOP_UP);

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

            telemetry.addData(
                    "Shooter Velocity", shooter.getVelocity()
            );

            telemetry.addData(
                    "Intake Velocity", intake.getVelocity()
            );

            if (follower.currentPath() != null) {
                telemetry.addData(
                        "Distance Remaining",
                        follower.distanceToEndpoint()
                );

                telemetry.addData(
                        "Path Number",
                        follower.pathIndex()
                );
            }

            telemetry.update();
        }

        stopMechanisms();
    }


    // Parking path

    public Path parkPath() {
        return Paths.curve(start, parkControl, park)
                .tangent();
    }
}