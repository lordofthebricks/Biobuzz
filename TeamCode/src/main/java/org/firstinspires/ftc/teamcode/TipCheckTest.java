package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

// Bench/field test for the "is the 1st tip tipped?" check. Nothing moves.
// Uses the same tag ID, pipelines and freshness rule as Auto1stTipShootCollectPark.
//
//   Live: shows every tag the Limelight sees and how often it sees TIP_TAG_ID (detection rate).
//   A          = run the exact auto check (all TIP_PIPELINES) and show the verdict.
//   Dpad up/dn = switch pipeline (0-9) to compare pipelines in this lighting.
//   B          = reset the detection-rate counters.
//
// Lighting test: run it standing in front of the tip with lights on, dimmed, a phone torch shining on the tag,
// the robot at its real shooting spot, etc. You want ~100% detection on every pipeline you rely on.
@TeleOp(name = "Tip Check Test", group = "Test")
public class TipCheckTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        int pipeline = Auto1stTipShootCollectPark.TIP_PIPELINES[0];
        int tagId = Auto1stTipShootCollectPark.TIP_TAG_ID;

        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(pipeline);
        limelight.start();

        int samples = 0, freshSamples = 0, tagSamples = 0;
        String verdict = "(press A to run the auto check)";
        boolean lastUp = false, lastDown = false, lastA = false;

        telemetry.addLine("Tip Check Test ready. Press START. Nothing will move.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // ---- Controls ----
            if (gamepad1.dpad_up && !lastUp) pipeline = Math.min(9, pipeline + 1);
            if (gamepad1.dpad_down && !lastDown) pipeline = Math.max(0, pipeline - 1);
            if ((gamepad1.dpad_up && !lastUp) || (gamepad1.dpad_down && !lastDown)) {
                limelight.pipelineSwitch(pipeline);
                sleep(BiobuzzAutoBase.LL_PIPELINE_SWITCH_MS);
                samples = freshSamples = tagSamples = 0;
            }
            if (gamepad1.b) samples = freshSamples = tagSamples = 0;
            if (gamepad1.a && !lastA) {
                verdict = runAutoCheck(limelight, tagId);
                limelight.pipelineSwitch(pipeline);
                sleep(BiobuzzAutoBase.LL_PIPELINE_SWITCH_MS);
            }
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastA = gamepad1.a;

            // ---- Live readout ----
            LLResult result = limelight.getLatestResult();
            boolean fresh = BiobuzzAutoBase.isFresh(result);
            boolean hasTag = BiobuzzAutoBase.resultHasTag(result, tagId);
            samples++;
            if (fresh) freshSamples++;
            if (hasTag) tagSamples++;

            telemetry.addData("Looking for tag", tagId);
            telemetry.addData("Pipeline (dpad)", pipeline);
            telemetry.addData("Auto pipelines", java.util.Arrays.toString(Auto1stTipShootCollectPark.TIP_PIPELINES));
            telemetry.addLine();
            telemetry.addData("RIGHT NOW", hasTag ? "TAG SEEN -> NOT tipped"
                    : fresh ? "tag NOT seen -> auto would say TIPPED" : "NO FRESH FRAMES (camera problem)");
            telemetry.addData("Detection rate", "%d%% of fresh frames (%d / %d)",
                    freshSamples == 0 ? 0 : 100 * tagSamples / freshSamples, tagSamples, freshSamples);
            telemetry.addData("Fresh frames", "%d%% of checks", samples == 0 ? 0 : 100 * freshSamples / samples);
            telemetry.addLine();
            telemetry.addData("Last auto check (A)", verdict);
            telemetry.addLine();

            LLStatus status = limelight.getStatus();
            telemetry.addData("Limelight", "connected=%b running=%b", limelight.isConnected(), limelight.isRunning());
            if (status != null) {
                telemetry.addData("Status", "pipeline %d (%s)  fps %.0f  temp %.0fC",
                        status.getPipelineIndex(), status.getPipelineType(), status.getFps(), status.getTemp());
            }
            if (result != null) {
                telemetry.addData("Frame age", "%d ms (limit %d)", result.getStaleness(),
                        BiobuzzAutoBase.LL_MAX_STALENESS_MS);
                if (result.getFiducialResults() == null || result.getFiducialResults().isEmpty()) {
                    telemetry.addLine("Tags in view: none");
                } else {
                    for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                        telemetry.addLine(String.format(Locale.US, "Tag %d%s  x %.1f°  y %.1f°  area %.2f%%",
                                tag.getFiducialId(), tag.getFiducialId() == tagId ? " (TIP)" : "",
                                tag.getTargetXDegrees(), tag.getTargetYDegrees(), tag.getTargetArea()));
                    }
                }
            } else {
                telemetry.addLine("No result from Limelight yet");
            }
            telemetry.addLine();
            telemetry.addLine("A = auto check | dpad = pipeline | B = reset rate");
            telemetry.update();
            sleep(20);
        }
        limelight.stop();
    }

    // Same logic as BiobuzzAutoBase.checkTag(): try each pipeline for TAG_CHECK_TIMEOUT_S, stop when seen.
    private String runAutoCheck(Limelight3A limelight, int tagId) {
        int[] pipelines = Auto1stTipShootCollectPark.TIP_PIPELINES;
        double timeoutS = Auto1stTipShootCollectPark.TAG_CHECK_TIMEOUT_S;
        StringBuilder note = new StringBuilder();
        boolean seen = false, anyFresh = false;
        ElapsedTime timer = new ElapsedTime();

        for (int p : pipelines) {
            if (!opModeIsActive() || seen) break;
            limelight.pipelineSwitch(p);
            sleep(BiobuzzAutoBase.LL_PIPELINE_SWITCH_MS);
            int fresh = 0;
            timer.reset();
            while (opModeIsActive() && timer.seconds() < timeoutS) {
                LLResult r = limelight.getLatestResult();
                if (BiobuzzAutoBase.isFresh(r)) fresh++;
                if (BiobuzzAutoBase.resultHasTag(r, tagId)) {
                    seen = true;
                    break;
                }
                sleep(10);
            }
            if (fresh > 0) anyFresh = true;
            note.append(String.format(Locale.US, "P%d %s  ", p, seen ? "SEEN" : "no"));
        }

        String outcome;
        if (seen) outcome = "NOT TIPPED";
        else if (!anyFresh) outcome = Auto1stTipShootCollectPark.NO_CAMERA_MEANS_TIPPED
                ? "NO CAMERA -> treated as TIPPED" : "NO CAMERA -> treated as NOT tipped";
        else outcome = "TIPPED";
        return outcome + " | " + note.toString().trim();
    }
}
