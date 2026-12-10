package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;
import java.util.Locale;

// TEST ONLY. Shows every hive AprilTag the Limelight sees.
// Does not drive. Push the robot by hand or drive it with another OpMode first.
//
// Tag IDs (BIOBUZZ Competition Manual 9.9):
//   30-33 red CELL, far from the audience
//   34-37 red CELL, audience side
//   38-41 blue CELL, audience side
//   42-45 blue CELL, far from the audience
@TeleOp(name = "LimelightTagTest", group = "Test")
public class LimelightTagTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);   // pipeline 0 = AprilTag pipeline
        limelight.start();

        telemetry.addData("Status", "Ready. PLAY, then point at the hive.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            LLResult result = limelight.getLatestResult();

            if (result == null || !result.isValid()) {
                telemetry.addData("Tags", "NONE SEEN");
                telemetry.update();
                continue;
            }

            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            telemetry.addData("Tags seen", tags.size());
            telemetry.addData("Data age", "%d ms", result.getStaleness());

            for (LLResultTypes.FiducialResult t : tags) {
                int id = t.getFiducialId();

                // tx = left/right angle, ty = up/down angle (degrees)
                telemetry.addLine(String.format(Locale.US,
                        "ID %d %s | tx %.1f ty %.1f",
                        id, cellName(id),
                        t.getTargetXDegrees(), t.getTargetYDegrees()));

                // Tag position and tilt seen from the camera.
                // Needs "Full 3D" ON in the pipeline. The tilt numbers are
                // what should flip when the hive TIPS.
                Pose3D p = t.getTargetPoseCameraSpace();
                if (p != null) {
                    Position pos = p.getPosition().toUnit(DistanceUnit.INCH);
                    telemetry.addLine(String.format(Locale.US,
                            "     x %.1f y %.1f z %.1f in | pitch %.0f roll %.0f yaw %.0f",
                            pos.x, pos.y, pos.z,
                            p.getOrientation().getPitch(AngleUnit.DEGREES),
                            p.getOrientation().getRoll(AngleUnit.DEGREES),
                            p.getOrientation().getYaw(AngleUnit.DEGREES)));
                }
            }

            telemetry.update();
        }

        limelight.stop();
    }

    private static String cellName(int id) {
        if (id >= 30 && id <= 33) return "RED far";
        if (id >= 34 && id <= 37) return "RED audience";
        if (id >= 38 && id <= 41) return "BLUE audience";
        if (id >= 42 && id <= 45) return "BLUE far";
        return "other";
    }
}