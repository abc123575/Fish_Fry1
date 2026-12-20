package org.firstinspires.ftc.teamcode.opmode.ironclad;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

@TeleOp(name = "Turret Auto 2", group = "Turret")
public class TurretAutoAlignmentOpmode extends OpMode {
    private static final int APRILTAG_PIPELINE = 7;
    private static final int TARGET_TAG_ID = 40;

    private Limelight3A limelight;
    private final TurretMechanism turret = new TurretMechanism();

    // Step sizes for live PD tuning
    private final double[] stepSizes = {0.01, 0.001, 0.0001, 0.00001};
    private int stepIndex = 2;

    @Override
    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);

        turret.init(hardwareMap);

        telemetry.addLine("Initialized Turret Auto Align (Pipeline 7)");
        telemetry.update();
    }

    @Override
    public void start() {
        limelight.start();
        turret.resetTimer();
    }

    @Override
    public void loop() {
        FiducialResult targetTag = getTagBySpecificId(TARGET_TAG_ID);

        turret.update(targetTag);

        // 'B' button cycles through tuning step sizes
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        // D-pad left/right adjusts P gain
        if (gamepad1.dpadLeftWasPressed()) {
            turret.setkP(turret.getkP() - stepSizes[stepIndex]);
        }
        if (gamepad1.dpadRightWasPressed()) {
            turret.setkP(turret.getkP() + stepSizes[stepIndex]);
        }

        // D-pad up/down adjusts D gain
        if (gamepad1.dpadUpWasPressed()) {
            turret.setkD(turret.getkD() + stepSizes[stepIndex]);
        }
        if (gamepad1.dpadDownWasPressed()) {
            turret.setkD(turret.getkD() - stepSizes[stepIndex]);
        }

        if (targetTag != null) {
            telemetry.addData("cur ID", targetTag.getFiducialId());
            telemetry.addData("Target X (deg)", "%.2f", targetTag.getTargetXDegrees());
        } else {
            telemetry.addLine("No Tag Detected. Stopping Turret Motor");
        }

        telemetry.addLine("----------------------------------");
        telemetry.addData("Tuning P", "%.5f (D-Pad L/R)", turret.getkP());
        telemetry.addData("Tuning D", "%.5f (D-Pad U/D)", turret.getkD());
        telemetry.addData("Step Size", "%.5f (B Button)", stepSizes[stepIndex]);
        telemetry.update();
    }

    @Override
    public void stop() {
        turret.stop();
        if (limelight != null) {
            limelight.stop();
        }
    }

    private FiducialResult getTagBySpecificId(int targetId) {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            List<FiducialResult> fiducials = result.getFiducialResults();
            for (FiducialResult fiducial : fiducials) {
                if (fiducial.getFiducialId() == targetId) {
                    return fiducial;
                }
            }
        }
        return null;
    }
}