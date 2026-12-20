package org.firstinspires.ftc.teamcode.opmode.ironclad;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

@TeleOp(name = "IronClad TeleOp V13", group = "Competition")
public class IronCladTeleOpV13 extends OpMode {

    // ========================================
    // HARDWARE
    // ========================================

    private DcMotor frontLeft, frontRight;
    private DcMotor backLeft, backRight;

    // Expansion Hub: flywheel, front intake (ex-turntable), middleintake (port 3 unused)
    private DcMotor flywheel, intake, middleintake;

    private Servo turretHead;
    private CRServo kicker, blocker;

    private IMU imu;
    private Limelight3A limelight;

    // ========================================
    // DRIVE, INTAKE & BLOCKER CONSTANTS
    // ========================================

    private static final double DRIVE_SPEED = 1.0;
    private static final double INTAKE_SPEED = 1.0;
    private static final double MIDDLE_INTAKE_SPEED = -1.0;
    private static final double DEADZONE = 0.05;
    private static final double TRIGGER_ON_THRESHOLD = 0.15;
    private static final double TRIGGER_OFF_THRESHOLD = 0.08;

    // CRServo blocker (hold X to open/run, hold B to close/reverse, release to stop)
    private static final double BLOCKER_OPEN_POWER = 0.60;
    private static final double BLOCKER_CLOSE_POWER = -0.60;
    private double blockerPower = 0.0;

    // ========================================
    // SHOOTER CONSTANTS
    // ========================================

    private static final double FLYWHEEL_POWER = 1.0;
    private static final double SPIN_UP_MS = 400;

    private static final double KICKER_POWER = 0.60;
    private static final double KICKER_UP_MS = 1000;
    private static final double KICKER_DOWN_MS = 1000;

    private enum Phase { IDLE, SPIN_UP, KICK_UP, KICK_DOWN }

    private Phase phase = Phase.IDLE;
    private boolean flywheelOn = false;
    private boolean intakeLatched = false;

    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime flywheelTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    // ========================================
    // TURRET & LIMELIGHT PD AUTO-LOCK CONSTANTS
    // ========================================

    private static final int APRILTAG_PIPELINE = 7;
    private static final double GOAL_X_DEG = 0.0;
    private static final double ANGLE_TOLERANCE_DEG = 0.6;
    private static final double UNLOCK_TOLERANCE_DEG = 1.2;

    private static final double TURRET_HOME = 0.50;
    private static final double TURRET_MIN = 0.05;
    private static final double TURRET_MAX = 1.0;
    private static final double TURRET_AUTO_SIGN = 1.0;

    private static final double TURRET_KP = 0.0260;
    private static final double TURRET_KD = 0.0005;
    private static final double MAX_TURRET_STEP_PER_LOOP = 0.025;

    private double turretPosition = TURRET_HOME;
    private double lastTurretError = 0.0;
    private boolean isLockedOn = false;

    // ========================================
    // INITIALIZATION
    // ========================================

    @Override
    public void init() {
        // Control Hub motors (original drive directions)
        backLeft = setupMotor("backLeft", DcMotorSimple.Direction.REVERSE);
        backRight = setupMotor("backRight", DcMotorSimple.Direction.FORWARD);
        frontLeft = setupMotor("frontLeft", DcMotorSimple.Direction.REVERSE);
        frontRight = setupMotor("frontRight", DcMotorSimple.Direction.FORWARD);

        // Expansion Hub motors (flywheel reversed, port 3 intentionally unused)
        flywheel = setupMotor("flywheel", DcMotorSimple.Direction.FORWARD);
        intake = setupMotor("intake", DcMotorSimple.Direction.FORWARD);
        middleintake = setupMotor("middleintake", DcMotorSimple.Direction.FORWARD);

        turretHead = hardwareMap.get(Servo.class, "turretHead");
        turretHead.setPosition(TURRET_HOME);

        blocker = setupCRServo("Blocker");
        kicker = setupCRServo("kicker");

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        telemetry.addLine("IRONCLAD V13 READY: Verify blocker direction gently on X/B.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("===== PRE-MATCH CHECK =====");
        telemetry.addData("Battery", "%.2f V", batteryVoltage());
        telemetry.addData("Blocker Port", blocker.getConnectionInfo());
        telemetry.addData("Turret Port", turretHead.getConnectionInfo());
        telemetry.addData("Kicker Port", kicker.getConnectionInfo());
        telemetry.update();
    }

    @Override
    public void start() {
        intakeLatched = false;
        lastTurretError = 0.0;
        isLockedOn = false;
        loopTimer.reset();

        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();
    }

    // ========================================
    // MAIN LOOP
    // ========================================

    @Override
    public void loop() {
        double dt = Math.min(Math.max(loopTimer.seconds(), 0.005), 0.05);
        loopTimer.reset();

        // 1. MECANUM DRIVE (GAMEPAD 1)
        double y = deadzone(-gamepad1.left_stick_y);
        double x = deadzone(gamepad1.left_stick_x);
        double rx = deadzone(gamepad1.right_stick_x);
        double scale = Math.max(1.0, Math.abs(y) + Math.abs(x) + Math.abs(rx));

        frontLeft.setPower((y + x + rx) / scale * DRIVE_SPEED);
        frontRight.setPower((y - x - rx) / scale * DRIVE_SPEED);
        backLeft.setPower((y - x + rx) / scale * DRIVE_SPEED);
        backRight.setPower((y + x - rx) / scale * DRIVE_SPEED);

        // 2. FRONT INTAKE (TRIGGERS) & MIDDLE INTAKE (BUMPERS)
        boolean in1Fwd = triggerActive(gamepad1.right_trigger, gamepad2.right_trigger, intakeLatched);
        boolean in1Rev = triggerActive(gamepad1.left_trigger, gamepad2.left_trigger, intakeLatched);
        double intakePower = directionalPower(in1Fwd, in1Rev, INTAKE_SPEED);
        intake.setPower(intakePower);

        boolean midFwd = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean midRev = gamepad1.left_bumper || gamepad2.left_bumper;
        double middlePower = directionalPower(midFwd, midRev, MIDDLE_INTAKE_SPEED);
        middleintake.setPower(middlePower);

        intakeLatched = (intakePower != 0.0 || middlePower != 0.0);

        // 3. BLOCKER CRSERVO CONTROL (HOLD X = OPEN, HOLD B = CLOSE)
        boolean blockerOpen = gamepad1.x || gamepad2.x;
        boolean blockerClose = gamepad1.b || gamepad2.b;
        blockerPower = directionalPower(blockerOpen, blockerClose, BLOCKER_OPEN_POWER);
        if (blockerClose && !blockerOpen) {
            blockerPower = BLOCKER_CLOSE_POWER;
        }
        blocker.setPower(blockerPower);

        // 4. SHOOTER START / STOP (Y = Start, A = Stop) & LIMELIGHT PD AUTO-LOCK
        boolean shootPressed = gamepad1.y || gamepad2.y;
        boolean stopPressed = gamepad1.a || gamepad2.a;

        if (shootPressed) {
            setFlywheel(true);
            if (phase == Phase.IDLE) {
                enter(Phase.SPIN_UP);
            }
        }
        if (stopPressed) {
            setFlywheel(false);
            kicker.setPower(0);
            enter(Phase.IDLE);
        }

        FiducialResult trackedTag = getBestAprilTag();
        boolean autoTrackActive = flywheelOn || shootPressed;

        if (autoTrackActive && trackedTag != null) {
            double tx = trackedTag.getTargetXDegrees();
            double error = (GOAL_X_DEG - tx) * TURRET_AUTO_SIGN;
            double absError = Math.abs(error);

            if (absError <= ANGLE_TOLERANCE_DEG || (isLockedOn && absError <= UNLOCK_TOLERANCE_DEG)) {
                isLockedOn = true;
            } else {
                isLockedOn = false;
                double dErrorDt = (error - lastTurretError) / dt;
                double pdOutput = (error * TURRET_KP) + (dErrorDt * TURRET_KD);
                double stepChange = Range.clip(pdOutput, -MAX_TURRET_STEP_PER_LOOP, MAX_TURRET_STEP_PER_LOOP);
                turretPosition = Range.clip(turretPosition + stepChange, TURRET_MIN, TURRET_MAX);
            }
            lastTurretError = error;
        } else {
            isLockedOn = false;
            lastTurretError = 0.0;
        }
        turretHead.setPosition(turretPosition);

        // 5. SHOOTER STATE MACHINE
        updateShooter();

        // 6. TELEMETRY
        telemetry.addLine("===== IRONCLAD V13 =====");
        telemetry.addData("Battery", "%.2f V", batteryVoltage());
        telemetry.addData("Intakes", "front=%.2f | mid=%.2f", intakePower, middlePower);
        telemetry.addData("Blocker CR", "%.2f (%s)", blockerPower,
                blockerPower > 0 ? "OPENING" : (blockerPower < 0 ? "CLOSING" : "STOPPED"));
        telemetry.addData("Auto-Lock", "%s | Tag: %s",
                isLockedOn ? "LOCKED" : (autoTrackActive ? "TRACKING" : "OFF"),
                trackedTag != null ? ("ID " + trackedTag.getFiducialId() + " tx=" + String.format("%.1f°", trackedTag.getTargetXDegrees())) : "NONE");
        telemetry.addData("Shooter Phase", "%s | Flywheel: %s", phase, flywheelOn ? "ON" : "OFF");
        telemetry.addData("Turret Pos", "%.3f", turretPosition);
        telemetry.update();
    }

    // ========================================
    // SHOOTER HELPERS
    // ========================================

    private void updateShooter() {
        switch (phase) {
            case SPIN_UP:
                if (flywheelTimer.milliseconds() >= SPIN_UP_MS) {
                    kicker.setPower(KICKER_POWER);
                    enter(Phase.KICK_UP);
                }
                break;
            case KICK_UP:
                if (phaseTimer.milliseconds() >= KICKER_UP_MS) {
                    kicker.setPower(-KICKER_POWER);
                    enter(Phase.KICK_DOWN);
                }
                break;
            case KICK_DOWN:
                if (phaseTimer.milliseconds() >= KICKER_DOWN_MS) {
                    kicker.setPower(0);
                    enter(Phase.IDLE);
                }
                break;
            default:
                break;
        }
    }

    private void enter(Phase next) {
        phase = next;
        phaseTimer.reset();
    }

    private void setFlywheel(boolean on) {
        if (flywheelOn == on) return;
        flywheelOn = on;
        flywheel.setPower(on ? FLYWHEEL_POWER : 0);
        if (on) flywheelTimer.reset();
    }

    // ========================================
    // GENERAL HELPERS
    // ========================================

    private boolean triggerActive(double g1, double g2, boolean wasActive) {
        double threshold = wasActive ? TRIGGER_OFF_THRESHOLD : TRIGGER_ON_THRESHOLD;
        return g1 > threshold || g2 > threshold;
    }

    private DcMotor setupMotor(String name, DcMotorSimple.Direction direction) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
        return motor;
    }

    private CRServo setupCRServo(String name) {
        CRServo servo = hardwareMap.get(CRServo.class, name);
        servo.setDirection(DcMotorSimple.Direction.FORWARD);
        servo.setPower(0);
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmEnable();
        }
        return servo;
    }

    private double deadzone(double value) {
        return Math.abs(value) < DEADZONE ? 0 : value;
    }

    private double directionalPower(boolean positive, boolean negative, double speed) {
        if (positive == negative) return 0;
        return positive ? speed : -speed;
    }

    private double batteryVoltage() {
        double voltage = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double reading = sensor.getVoltage();
            if (reading > 0) voltage = Math.min(voltage, reading);
        }
        return Double.isInfinite(voltage) ? 0 : voltage;
    }

    private FiducialResult getBestAprilTag() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            List<FiducialResult> fiducials = result.getFiducialResults();
            if (fiducials != null && !fiducials.isEmpty()) {
                return fiducials.get(0);
            }
        }
        return null;
    }

    @Override
    public void stop() {
        if (kicker != null) kicker.setPower(0);
        if (blocker != null) blocker.setPower(0);
        if (limelight != null) limelight.stop();
        for (DcMotor motor : new DcMotor[] {
                frontLeft, frontRight, backLeft, backRight, intake, middleintake, flywheel
        }) {
            if (motor != null) motor.setPower(0);
        }
    }
}
