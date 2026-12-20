package org.firstinspires.ftc.teamcode.opmode.ironclad;

import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class TurretMechanism {
    private DcMotorEx turntable;

    private double kP = 0.0001;
    private double kD = 0.0000;
    private static final double GOAL_X = 0.0;
    private double lastError = 0.0;
    private static final double ANGLE_TOLERANCE = 0.2;
    private static final double MAX_POWER = 0.6;
    private double power = 0.0;

    private final ElapsedTime timer = new ElapsedTime();

    public void init(HardwareMap hwMap) {
        turntable = hwMap.get(DcMotorEx.class, "turntable");
        turntable.setDirection(DcMotorSimple.Direction.FORWARD);
        turntable.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turntable.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turntable.setPower(0.0);
    }

    public void setkP(double newKP) {
        kP = newKP;
    }

    public double getkP() {
        return kP;
    }

    public void setkD(double newKD) {
        kD = newKD;
    }

    public double getkD() {
        return kD;
    }

    public void resetTimer() {
        timer.reset();
        lastError = 0.0;
    }

    public void update(FiducialResult targetTag) {
        double deltaTime = timer.seconds();
        timer.reset();

        if (targetTag == null) {
            stop();
            lastError = 0.0;
            return;
        }

        double error = GOAL_X - targetTag.getTargetXDegrees();
        double pTerm = error * kP;

        double dTerm = 0.0;
        if (deltaTime > 0.0001) {
            dTerm = ((error - lastError) / deltaTime) * kD;
        }

        if (Math.abs(error) < ANGLE_TOLERANCE) {
            power = 0.0;
        } else {
            power = Range.clip(pTerm + dTerm, -MAX_POWER, MAX_POWER);
        }

        turntable.setPower(power);
        lastError = error;
    }

    public void stop() {
        power = 0.0;
        if (turntable != null) {
            turntable.setPower(0.0);
        }
    }
}