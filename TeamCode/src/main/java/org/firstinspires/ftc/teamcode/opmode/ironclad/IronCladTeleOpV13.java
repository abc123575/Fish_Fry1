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

    private DcMotor flywheel, intake, intake2, turntable;

    private Servo turretHead, blocker;
    private CRServo kicker;

    private IMU imu;
    private Limelight3A limelight;

    // ========================================
    // DRIVE & INTAKE CONSTANTS
    // ========================================

    private static final double DRIVE_SPEED = 1.0;
    private static final double INTAKE_SPEED = 1.0;
    private static final double INTAKE2_SPEED = -1.0;
    private static final double DEADZONE = 0.05;
    private static final double TRIGGER_THRESHOLD = 0.10;

    // ========================================
    // BLOCKER SERVO CONSTANTS (X = OPEN, B = CLOSE)
    // ========================================

    private static final double BLOCKER_OPEN_POS = 0.80;
    private static final double BLOCKER_CLOSED_POS = 0.20;
    private double blockerPosition = BLOCKER_CLOSED_POS;

    // ========================================
    // 4-POCKET CAROUSEL & SHOOTER CONSTANTS
    // ========================================

    private static final double POCKET_TICKS = 134.425;
    private static final double INTAKE_OFFSET_TICKS = POCKET_TICKS / 2.0;
    private static final int POCKET_TOLERANCE = 3;

    private static final double INDEX_POWER = 0.30;
    private static final double INDEX_TIMEOUT_MS = 1500;

    private static final double FLYWHEEL_POWER = 1.0;
    private static final double SPIN_UP_MS = 1000;

    private static final double KICKER_POWER = 0.60;
    private static final double KICKER_UP_MS = 1000;
    private static final double KICKER_DOWN_MS = 1000;

    private enum Phase { IDLE, SPIN_UP, KICK_UP, KICK_DOWN, INDEX, INDEX_FAULT }

    private Phase phase = Phase.IDLE;
    private boolean flywheelOn = false;
    private boolean intakeMode = false; // Auto-controlled: true only when intake 1 or 2 is active
    private int pocketIndex = 0;
    private int pocketTarget = 0;

    private boolean prevRight, prevLeft;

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
    private static final double TURRET_AUTO_SIGN = 1.0; // Flip to -1.0 if turret turns away from tag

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
        // Control Hub motors
        backLeft = setupMotor("backLeft", DcMotorSimple.Direction.REVERSE);
        backRight = setupMotor("backRight", DcMotorSimple.Direction.FORWARD);
        frontLeft = setupMotor("frontLeft", DcMotorSimple.Direction.REVERSE);
        frontRight = setupMotor("frontRight", DcMotorSimple.Direction.FORWARD);

        // Expansion Hub motors
        flywheel = setupMotor("flywheel", DcMotorSimple.Direction.FORWARD);
        intake = setupMotor("intake", DcMotorSimple.Direction.FORWARD);
        intake2 = setupMotor("intake2", DcMotorSimple.Direction.FORWARD);

        // Turntable carousel encoder setup
        turntable = hardwareMap.get(DcMotor.class, "turntable");
        turntable.setDirection(DcMotorSimple.Direction.FORWARD);
        turntable.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turntable.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pocketIndex = 0;
        pocketTarget = 0;
        turntable.setTargetPosition(0);
        turntable.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turntable.setPower(0);

        // Control Hub servos (matches Robot Config exactly)
        blocker = hardwareMap.get(Servo.class, "Blocker"); // Servo 1
        blocker.setPosition(blockerPosition);

        turretHead = hardwareMap.get(Servo.class, "turretHead"); // Servo 4
        turretHead.setPosition(TURRET_HOME);

        kicker = hardwareMap.get(CRServo.class, "kicker"); // Servo 5
        kicker.setDirection(DcMotorSimple.Direction.FORWARD);
        kicker.setPower(0);
        if (kicker instanceof PwmControl) {
            ((PwmControl) kicker).setPwmEnable();
        }

        // Built-in IMU
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));

        // Limelight 3A (USB)
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);

        telemetry.addLine("IRONCLAD V13 READY: Align pocket & kicker down before START.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("===== PRE-MATCH CHECK =====");
        telemetry.addData("Battery", "%.2f V", batteryVoltage());
        telemetry.addData("Turntable Zero", "%d ticks", turntable.getCurrentPosition());
        telemetry.addData("Blocker Port", blocker.getConnectionInfo());
        telemetry.addData("Turret Port", turretHead.getConnectionInfo());
        telemetry.addData("Kicker Port", kicker.getConnectionInfo());
        telemetry.update();
    }

    @Override
    public void start() {
        prevRight = gamepad2.dpad_right;
        prevLeft = gamepad2.dpad_left;

        lastTurretError = 0.0;
        isLockedOn = false;
        loopTimer.reset();
        limelight.start();
    }

    // ========================================
    // MAIN LOOP
    // ========================================

    @Override
    public void loop() {
        double dt = Math.min(Math.max(loopTimer.seconds(), 0.005), 0.05);
        loopTimer.reset();

        // ----------------------------------------
        // 1. MECANUM DRIVE (GAMEPAD 1)
        // ----------------------------------------
        double y = deadzone(-gamepad1.left_stick_y);
        double x = deadzone(gamepad1.left_stick_x);
        double rx = deadzone(gamepad1.right_stick_x);
        double scale = Math.max(1.0, Math.abs(y) + Math.abs(x) + Math.abs(rx));

        frontLeft.setPower((y + x + rx) / scale * DRIVE_SPEED);
        frontRight.setPower((y - x - rx) / scale * DRIVE_SPEED);
        backLeft.setPower((y - x + rx) / scale * DRIVE_SPEED);
        backRight.setPower((y + x - rx) / scale * DRIVE_SPEED);

        // ----------------------------------------
        // 2. SEPARATE INTAKES & OUTTAKES
        //    Right Trigger = intake 1 | Left Trigger = outtake 1
        //    Right Bumper  = intake 2 | Left Bumper  = outtake 2
        // ----------------------------------------
        boolean in1Fwd = gamepad1.right_trigger > TRIGGER_THRESHOLD || gamepad2.right_trigger > TRIGGER_THRESHOLD;
        boolean in1Rev = gamepad1.left_trigger > TRIGGER_THRESHOLD || gamepad2.left_trigger > TRIGGER_THRESHOLD;
        double intakePower = directionalPower(in1Fwd, in1Rev, INTAKE_SPEED);
        intake.setPower(intakePower);

        boolean in2Fwd = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean in2Rev = gamepad1.left_bumper || gamepad2.left_bumper;
        double intake2Power = directionalPower(in2Fwd, in2Rev, INTAKE2_SPEED);
        intake2.setPower(intake2Power);

        boolean intakeActive = (intakePower != 0.0 || intake2Power != 0.0);

        // ----------------------------------------
        // 3. BLOCKER CONTROL (X = Open, B = Close)
        // ----------------------------------------
        if (gamepad1.x || gamepad2.x) {
            blockerPosition = BLOCKER_OPEN_POS;
        }
        if (gamepad1.b || gamepad2.b) {
            blockerPosition = BLOCKER_CLOSED_POS;
        }
        blocker.setPosition(blockerPosition);

        // ----------------------------------------
        // 4. TURRET START / STOP (Y = Start, A = Stop) & LIMELIGHT PD AUTO-LOCK
        // ----------------------------------------
        if (gamepad1.y || gamepad2.y) {
            if (!intakeMode && phase != Phase.INDEX_FAULT) {
                setFlywheel(true);
                if (phase == Phase.IDLE) {
                    enter(Phase.SPIN_UP);
                }
            }
        }
        if (gamepad1.a || gamepad2.a) {
            setFlywheel(false);
            kicker.setPower(0);
            enter(Phase.IDLE);
        }

        FiducialResult trackedTag = getBestAprilTag();
        boolean autoTrackActive = flywheelOn || (gamepad1.y || gamepad2.y);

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

        // ----------------------------------------
        // 5. 4-POCKET CAROUSEL & SHOOTER STATE MACHINE
        //    Turntable shifts to INTAKE_OFFSET automatically when intake is active
        // ----------------------------------------
        boolean stepRight = gamepad2.dpad_right && !prevRight;
        boolean stepLeft = gamepad2.dpad_left && !prevLeft;
        prevRight = gamepad2.dpad_right;
        prevLeft = gamepad2.dpad_left;

        if (phase == Phase.IDLE) {
            if (intakeActive != intakeMode) {
                intakeMode = intakeActive;
                if (intakeMode) {
                    setFlywheel(false);
                }
                indexCarousel();
            } else if (!intakeMode && gamepad2.dpad_right != gamepad2.dpad_left && (stepRight || stepLeft)) {
                pocketIndex += stepRight ? 1 : -1;
                indexCarousel();
            }
        }

        updateShooter();

        // ----------------------------------------
        // 6. TELEMETRY (WITH INTAKE DIAGNOSTICS)
        // ----------------------------------------
        telemetry.addLine("===== IRONCLAD V13 =====");
        telemetry.addData("Battery", "%.2f V", batteryVoltage());
        telemetry.addData("Intake Raw (G1)", "R2=%.2f L2=%.2f R1=%b L1=%b",
                gamepad1.right_trigger, gamepad1.left_trigger,
                gamepad1.right_bumper, gamepad1.left_bumper);
        telemetry.addData("Intake Cmd", "in1=%.2f | in2=%.2f | mode=%s",
                intakePower, intake2Power, intakeMode ? "INTAKE" : "SHOOT");
        telemetry.addData("Auto-Lock", "%s | Tag: %s",
                isLockedOn ? "LOCKED" : (autoTrackActive ? "TRACKING" : "OFF"),
                trackedTag != null ? ("ID " + trackedTag.getFiducialId() + " tx=" + String.format("%.1f°", trackedTag.getTargetXDegrees())) : "NONE");
        telemetry.addData("Carousel (Auto)", "%s | Pocket %d/4 (%d/%d ticks)",
                intakeMode ? "INTAKE OFFSET" : "SHOOT ALIGN",
                Math.floorMod(pocketIndex, 4) + 1,
                turntable.getCurrentPosition(),
                pocketTarget);
        telemetry.addData("Shooter Phase", "%s | Flywheel: %s", phase, flywheelOn ? "ON" : "OFF");
        telemetry.addData("Blocker Pos", "%.2f (%s)", blockerPosition,
                blockerPosition >= BLOCKER_OPEN_POS - 0.05 ? "OPEN" : "CLOSED");
        telemetry.addData("Turret Pos", "%.3f", turretPosition);
        if (phase == Phase.INDEX_FAULT) {
            telemetry.addLine("WARNING: Index timed out! Realign carousel and press A to reset.");
        }
        telemetry.update();
    }

    // ========================================
    // SHOOTER & CAROUSEL HELPERS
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
                    beginReturn();
                }
                break;
            case KICK_DOWN:
                if (phaseTimer.milliseconds() >= KICKER_DOWN_MS) {
                    kicker.setPower(0);
                    enter(Phase.IDLE);
                }
                break;
            case INDEX:
                if (atPocket()) {
                    turntable.setPower(0);
                    enter(Phase.IDLE);
                } else if (phaseTimer.milliseconds() >= INDEX_TIMEOUT_MS) {
                    turntable.setPower(0);
                    setFlywheel(false);
                    enter(Phase.INDEX_FAULT);
                }
                break;
            default:
                break;
        }
    }

    private void indexCarousel() {
        pocketTarget = (int) Math.round(pocketIndex * POCKET_TICKS + (intakeMode ? INTAKE_OFFSET_TICKS : 0));
        turntable.setTargetPosition(pocketTarget);
        turntable.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turntable.setPower(INDEX_POWER);
        enter(Phase.INDEX);
    }

    private boolean atPocket() {
        return Math.abs(turntable.getCurrentPosition() - pocketTarget) <= POCKET_TOLERANCE;
    }

    private void beginReturn() {
        kicker.setPower(-KICKER_POWER);
        enter(Phase.KICK_DOWN);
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

    private DcMotor setupMotor(String name, DcMotorSimple.Direction direction) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
        return motor;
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
        if (limelight != null) limelight.stop();
        for (DcMotor motor : new DcMotor[] {
                frontLeft, frontRight, backLeft, backRight, intake, intake2, flywheel, turntable
        }) {
            if (motor != null) motor.setPower(0);
        }
    }
}