package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "LimelightTipTest", group = "Test")
public class LimelightTipTest extends LinearOpMode {

    private static final double TIP_DELAY_MS = 300;
    private static final double MAX_FRAME_AGE_MS = 200;
    private static final double MAX_FRAME_GAP_MS = 250;

    private int trackedCell = -1;
    private int visibleTags = 0;

    private boolean tipped = false;
    private boolean lastA = false;

    private double missingSince = -1;
    private double lastTimestamp = Double.NaN;
    private double lastFrameTime = -1;

    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {

        Limelight3A limelight = hardwareMap.get(
                Limelight3A.class, "limelight");

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.addLine("Limelight Ready");
        telemetry.update();

        waitForStart();

        timer.reset();

        try {
            while (opModeIsActive()) {

                double now = timer.milliseconds();

                // A = reset tip detection
                if (gamepad1.a && !lastA) {
                    trackedCell = -1;
                    tipped = false;
                    missingSince = -1;
                    visibleTags = 0;
                }

                lastA = gamepad1.a;

                LLResult result = limelight.getLatestResult();

                boolean fresh = result != null
                        && result.getStaleness() <= MAX_FRAME_AGE_MS
                        && result.getPipelineIndex() == 0;

                // Do not count a disconnected or frozen camera as a tip.
                if (!fresh || lastFrameTime < 0
                        || now - lastFrameTime > MAX_FRAME_GAP_MS) {
                    missingSince = -1;
                }

                // Process each new camera frame only once.
                if (fresh
                        && result.getTimestamp() != lastTimestamp) {

                    lastTimestamp = result.getTimestamp();
                    lastFrameTime = now;

                    int[] counts = new int[4];

                    // An invalid frame means no valid targets.
                    if (result.isValid()) {

                        for (LLResultTypes.FiducialResult tag
                                : result.getFiducialResults()) {

                            int cell = getCell(tag.getFiducialId());

                            if (cell != -1) {
                                counts[cell]++;
                            }
                        }
                    }

                    // Automatically select a CELL when exactly
                    // one CELL's tags are visible.
                    if (trackedCell == -1) {

                        int detectedCell = -1;
                        int cellsSeen = 0;

                        for (int i = 0; i < 4; i++) {
                            if (counts[i] > 0) {
                                detectedCell = i;
                                cellsSeen++;
                            }
                        }

                        if (cellsSeen == 1) {
                            trackedCell = detectedCell;
                        }
                    }

                    // Monitor the selected CELL.
                    if (trackedCell != -1 && !tipped) {

                        visibleTags = counts[trackedCell];

                        if (visibleTags > 0) {

                            // CELL is still visible.
                            missingSince = -1;

                        } else {

                            // CELL has disappeared.
                            if (missingSince < 0) {
                                missingSince = now;
                            }

                            // Missing continuously for 300 ms.
                            if (now - missingSince >= TIP_DELAY_MS) {
                                tipped = true;
                            }
                        }

                    } else if (trackedCell != -1) {
                        visibleTags = counts[trackedCell];
                    }
                }

                boolean cameraWorking = fresh
                        && lastFrameTime >= 0
                        && now - lastFrameTime <= MAX_FRAME_GAP_MS;

                // TELEMETRY

                telemetry.addData("Camera",
                        cameraWorking ? "WORKING" : "NO FRESH DATA");

                telemetry.addData("Tracking",
                        getCellName(trackedCell));

                telemetry.addData("Visible Tags", visibleTags);

                if (tipped) {

                    telemetry.addData("HIVE", "TIP DETECTED!");

                } else if (!cameraWorking) {

                    telemetry.addData("HIVE", "CAMERA UNAVAILABLE");

                } else if (trackedCell == -1) {

                    telemetry.addData("HIVE",
                            "WAITING FOR ONE CELL");

                } else if (missingSince >= 0) {

                    telemetry.addData("HIVE", "POSSIBLE TIP");

                    telemetry.addData("Missing Time",
                            "%.0f / %.0f ms",
                            now - missingSince,
                            TIP_DELAY_MS);

                } else {

                    telemetry.addData("HIVE", "CELL VISIBLE");
                }

                telemetry.addData("Tip Detected", tipped);
                telemetry.addLine("Press A to reset");

                telemetry.update();

                sleep(10);
            }

        } finally {
            limelight.stop();
        }
    }

    // Determine which CELL an AprilTag belongs to.
    private int getCell(int id) {

        if (id >= 30 && id <= 33) return 0;
        if (id >= 34 && id <= 37) return 1;
        if (id >= 38 && id <= 41) return 2;
        if (id >= 42 && id <= 45) return 3;

        return -1;
    }

    private String getCellName(int cell) {

        switch (cell) {
            case 0: return "RED FAR (30-33)";
            case 1: return "RED AUDIENCE (34-37)";
            case 2: return "BLUE AUDIENCE (38-41)";
            case 3: return "BLUE FAR (42-45)";
            default: return "NONE";
        }
    }
}