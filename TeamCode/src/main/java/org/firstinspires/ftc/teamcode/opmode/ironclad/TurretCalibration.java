
package org.firstinspires.ftc.teamcode.opmode.ironclad;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret Calibration", group = "Test")
public class TurretCalibration extends OpMode {

    private Servo turret;
    private double position;
    private boolean previousLeft;
    private boolean previousRight;

    @Override
    public void init() {
        turret = hardwareMap.get(Servo.class, "turretHead");
        position = turret.getPosition();
    }

    @Override
    public void loop() {

        // Fine adjustment
        if (gamepad1.dpad_left && !previousLeft) {
            position -= 0.005;
        }

        if (gamepad1.dpad_right && !previousRight) {
            position += 0.005;
        }

        previousLeft = gamepad1.dpad_left;
        previousRight = gamepad1.dpad_right;

        // Keep within valid servo range
        position = Range.clip(position, 0.0, 1.0);

        // Only command movement while holding A
        if (gamepad1.a) {
            turret.setPosition(position);
        }

        telemetry.addData("Requested Position", "%.4f", position);
        telemetry.addData("Commanded Position", "%.4f", turret.getPosition());
        telemetry.addLine("D-Pad Left/Right: Adjust position");
        telemetry.addLine("Hold A: Apply position");
        telemetry.update();
    }
}
