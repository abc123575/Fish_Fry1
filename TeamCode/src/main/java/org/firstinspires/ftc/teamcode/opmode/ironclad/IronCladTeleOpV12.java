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

@TeleOp(name = "IronClad TeleOp V12", group = "Competition")
public class IronCladTeleOpV12 extends OpMode {

    // ========================================
    // HARDWARE
    // ========================================

    private DcMotor frontLeft, frontRight;
    private DcMotor backLeft,  backRight;

    private DcMotor flywheel, intake, intake2, turntable;

    private Servo turretHead, rgbLight;
    private CRServo kicker;

    private IMU imu;
    private Limelight3A limelight;

    // ========================================
    // MOTOR & SERVO SETTINGS
    // ========================================

    private static final double DRIVE_SPEED = 1.0;
    private static final double INTAKE_SPEED = 1.0;
    private static final double INTAKE_SPEED2 = -1.0;

    private static final double FLYWHEEL_SPEED = 1.0;
    private static final double TURNTABLE_SPEED = 0.23;
    private static final double TURNTABLE_ALIGN_SPEED = 0.25;     // G2 R2 fine alignment speed (0.25)
    private static final double TURNTABLE_CONT_CCW_SPEED = -0.10; // Flip sign if CCW is positive on your motor
    private static final double TURNTABLE_POS_SPEED = 0.30;

    // 25-degree step relative to kicker zero (encoder ticks = 0 at kicker zero)
    private static final double TURNTABLE_STEP_DEG = 25.0;
    private static final double TURNTABLE_MOTOR_CPR = 537.7; // Update to your motor's ticks/rev
    private static final double TURNTABLE_GEAR_RATIO = 1.0;  // Motor revs per 1 turntable rev
    private static final int TURNTABLE_25_DEG_TICKS = Math.max(1, (int) Math.round(
            (TURNTABLE_STEP_DEG / 360.0) * TURNTABLE_GEAR_RATIO * TURNTABLE_MOTOR_CPR
    ));
    private static final int TURNTABLE_POS_TOLERANCE_TICKS = 3;

    private static final double KICKER_SPEED = 0.60;
    private static final double DEADZONE = 0.05;
    private static final double TRIGGER_THRESHOLD = 0.10;

    private static final double TURRET_HOME = 0.50;
    private double turretPosition = TURRET_HOME;
    private static final double TURRET_STEP = 0.05;
    private static final double TURRET_MIN = 0.05;
    private static final double TURRET_MAX = 0.95;
    private static final double TURRET_AUTO_SIGN = 1.0; // Flip to -1.0 if turret turns away from tag

    private boolean lastRB, lastLB;
    private boolean lastG2DpadRight;
    private int turntableTargetTicks = 0;
    private boolean turntableManualMode = false;

    // ========================================
    // LIMELIGHT & TURRET PD SETTINGS
    // ========================================

    private static final int APRILTAG_PIPELINE = 7; // Pipeline 7: 30-45 apriltag
    private static final double GOAL_X_DEG = 0.0;
    private static final double ANGLE_TOLERANCE_DEG = 0.5;
    private static final double MAX_TURRET_STEP_PER_LOOP = 0.025;
    private static final double MIN_EFFECTIVE_STEP = 0.002;

    // Fixed PD gains (live tuning disabled)
    private static final double TURRET_KP = 0.0260;
    private static final double TURRET_KD = 0.0000;
    private double lastTurretError = 0.0;

    private final ElapsedTime pdTimer = new ElapsedTime();

    // ========================================
    // INITIALIZATION
    // ========================================

    @Override
    public void init() {

        // Control Hub motors
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");

        // Expansion Hub motors
        flywheel = hardwareMap.get(DcMotor.class, "flywheel");
        intake = hardwareMap.get(DcMotor.class, "intake");
        turntable = hardwareMap.get(DcMotor.class, "turntable");
        intake2 = hardwareMap.get(DcMotor.class, "intake2");

        // Control Hub servos
        rgbLight = hardwareMap.get(Servo.class, "RGB_light");
        turretHead = hardwareMap.get(Servo.class, "turretHead");
        kicker = hardwareMap.get(CRServo.class, "kicker");

        // Drive configuration
        setupMotor(frontLeft, DcMotorSimple.Direction.REVERSE);
        setupMotor(backLeft, DcMotorSimple.Direction.REVERSE);
        setupMotor(frontRight, DcMotorSimple.Direction.FORWARD);
        setupMotor(backRight, DcMotorSimple.Direction.FORWARD);

        // Mechanism motor configuration
        setupMotor(flywheel, DcMotorSimple.Direction.FORWARD);
        setupMotor(intake, DcMotorSimple.Direction.FORWARD);
        setupMotor(intake2, DcMotorSimple.Direction.FORWARD);

        // Turntable encoder setup (align at kicker zero before start; ticks = 0 is kicker zero)
        turntable.setDirection(DcMotorSimple.Direction.FORWARD);
        turntable.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turntable.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turntableTargetTicks = 0;
        turntable.setTargetPosition(turntableTargetTicks);
        turntable.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turntable.setPower(0);

        // Servo home & PWM setup
        turretHead.setPosition(TURRET_HOME);
        rgbLight.setPosition(0.5);
        kicker.setDirection(DcMotorSimple.Direction.FORWARD);
        kicker.setPower(0);
        enablePWM(kicker);

        // Built-in IMU
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters imuParams = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        );
        imu.initialize(imuParams);

        // Limelight 3A setup
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);

        stopAll();

        telemetry.addLine("IRONCLAD TELEOP V11 READY (Fixed PD, Live Tuning OFF)");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("===== PRE-MATCH CHECK =====");
        telemetry.addData("Battery", "%.2f V", batteryVoltage());
        telemetry.addData("Turntable Zero Ticks", "%d", turntable.getCurrentPosition());
        telemetry.addData("Turret Port", turretHead.getConnectionInfo());
        telemetry.addData("Kicker Port", kicker.getConnectionInfo());
        telemetry.update();
    }

    @Override
    public void start() {
        stopAll();
        lastRB = gamepad2.right_bumper;
        lastLB = gamepad2.left_bumper;
        lastG2DpadRight = gamepad2.dpad_right;
        lastTurretError = 0.0;
        pdTimer.reset();
        limelight.start();
    }

    // ========================================
    // HARDWARE HELPERS
    // ========================================

    private void setupMotor(DcMotor motor, DcMotorSimple.Direction direction) {
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
    }

    private void enablePWM(Object servo) {
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmEnable();
        }
    }

    private String pwmStatus(Object servo) {
        if (servo instanceof PwmControl) {
            return ((PwmControl) servo).isPwmEnabled() ? "ENABLED" : "DISABLED";
        }
        return "Unavailable";
    }

    private double deadzone(double value) {
        return Math.abs(value) < DEADZONE ? 0 : value;
    }

    private double directionalPower(boolean positive, boolean negative, double speed) {
        if (positive == negative) {
            return 0;
        }
        return positive ? speed : -speed;
    }

    private double batteryVoltage() {
        double voltage = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double reading = sensor.getVoltage();
            if (reading > 0) {
                voltage = Math.min(voltage, reading);
            }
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

    // ========================================
    // MAIN TELEOP LOOP
    // ========================================

    @Override
    public void loop() {

        // GAMEPAD 1: MECANUM DRIVE
        double y = deadzone(-gamepad1.left_stick_y);
        double x = deadzone(gamepad1.left_stick_x);
        double rx = deadzone(gamepad1.right_stick_x);

        double denominator = Math.max(
                Math.abs(y) + Math.abs(x) + Math.abs(rx),
                1.0
        );

        frontLeft.setPower((y + x + rx) / denominator * DRIVE_SPEED);
        frontRight.setPower((y - x - rx) / denominator * DRIVE_SPEED);
        backLeft.setPower((y - x + rx) / denominator * DRIVE_SPEED);
        backRight.setPower((y + x - rx) / denominator * DRIVE_SPEED);

        // GAMEPAD 1: INTAKES
        double intakePower = directionalPower(
                gamepad1.right_trigger > TRIGGER_THRESHOLD,
                gamepad1.left_trigger > TRIGGER_THRESHOLD,
                INTAKE_SPEED
        );
        intake.setPower(intakePower);

        double intake2Power = directionalPower(
                gamepad1.right_bumper,
                gamepad1.left_bumper,
                INTAKE_SPEED2
        );
        intake2.setPower(intake2Power);

        // GAMEPAD 2: FLYWHEEL (L2 only)
        double flywheelPower = (gamepad2.left_trigger > TRIGGER_THRESHOLD) ? FLYWHEEL_SPEED : 0.0;
        flywheel.setPower(-flywheelPower);

        // GAMEPAD 2: TURNTABLE (R2 = 0.25 align, D-Pad Left = CCW, B/X = directional, D-Pad Right = +25 deg step)
        double manualTurntablePower;
        if (gamepad2.right_trigger > TRIGGER_THRESHOLD) {
            manualTurntablePower = TURNTABLE_ALIGN_SPEED;
        } else if (gamepad2.dpad_left) {
            manualTurntablePower = TURNTABLE_CONT_CCW_SPEED;
        } else {
            manualTurntablePower = directionalPower(
                    gamepad2.b,
                    gamepad2.x,
                    TURNTABLE_SPEED
            );
        }

        if (manualTurntablePower != 0.0) {
            if (turntable.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                turntable.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            turntable.setPower(manualTurntablePower);
            turntableManualMode = true;
            turntableTargetTicks = turntable.getCurrentPosition();
        } else {
            if (turntableManualMode) {
                turntable.setPower(0.0);
                turntableTargetTicks = turntable.getCurrentPosition();
                turntable.setTargetPosition(turntableTargetTicks);
                turntable.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                turntableManualMode = false;
            }

            if (gamepad2.dpad_right && !lastG2DpadRight) {
                turntableTargetTicks += TURNTABLE_25_DEG_TICKS;
                turntable.setTargetPosition(turntableTargetTicks);
                turntable.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }

            if (turntable.getMode() == DcMotor.RunMode.RUN_TO_POSITION) {
                int tickError = turntableTargetTicks - turntable.getCurrentPosition();
                if (Math.abs(tickError) > TURNTABLE_POS_TOLERANCE_TICKS || turntable.isBusy()) {
                    turntable.setPower(TURNTABLE_POS_SPEED);
                } else {
                    turntable.setPower(0.0);
                }
            }
        }
        lastG2DpadRight = gamepad2.dpad_right;

        // LIMELIGHT APRILTAG DETECTION & PD TURRET AUTO-LOCK (Hold G1 X)
        FiducialResult trackedTag = getBestAprilTag();
        double dt = pdTimer.seconds();
        pdTimer.reset();

        boolean autoTrackActive = gamepad1.x;
        boolean lockedOn = false;

        if (autoTrackActive && trackedTag != null) {
            double tx = trackedTag.getTargetXDegrees();
            double error = (GOAL_X_DEG - tx) * TURRET_AUTO_SIGN;

            if (Math.abs(error) > ANGLE_TOLERANCE_DEG) {
                double pTerm = error * TURRET_KP;
                double dTerm = (dt > 0.0001) ? ((error - lastTurretError) / dt) * TURRET_KD : 0.0;
                double rawCmd = pTerm + dTerm;

                if (Math.abs(rawCmd) < MIN_EFFECTIVE_STEP) {
                    rawCmd = Math.copySign(MIN_EFFECTIVE_STEP, error);
                }

                double stepChange = Range.clip(rawCmd, -MAX_TURRET_STEP_PER_LOOP, MAX_TURRET_STEP_PER_LOOP);
                turretPosition = Range.clip(turretPosition + stepChange, TURRET_MIN, TURRET_MAX);
            } else {
                lockedOn = true;
            }
            lastTurretError = error;
        } else {
            lastTurretError = 0.0;

            // Manual turretHead nudges on Gamepad 2 LB / RB when not auto-tracking
            if (gamepad2.right_bumper && !lastRB && !gamepad2.left_bumper) {
                turretPosition = Range.clip(turretPosition + TURRET_STEP, TURRET_MIN, TURRET_MAX);
            }
            if (gamepad2.left_bumper && !lastLB && !gamepad2.right_bumper) {
                turretPosition = Range.clip(turretPosition - TURRET_STEP, TURRET_MIN, TURRET_MAX);
            }
        }
        turretHead.setPosition(turretPosition);
        lastRB = gamepad2.right_bumper;
        lastLB = gamepad2.left_bumper;

        // GAMEPAD 2: KICKER (CRServo) - Y = Forward, A = Reverse
        double kickerPower = directionalPower(
                gamepad2.y,
                gamepad2.a,
                KICKER_SPEED
        );
        kicker.setPower(kickerPower);

        // RGB LIGHT FEEDBACK
        if (lockedOn) {
            rgbLight.setPosition(0.8);
        } else if (autoTrackActive && trackedTag != null) {
            rgbLight.setPosition(0.72);
        } else if (flywheelPower > 0) {
            rgbLight.setPosition(0.65);
        } else {
            rgbLight.setPosition(0.5);
        }

        // TELEMETRY
        telemetry.addLine("===== IRONCLAD V11 =====");
        telemetry.addData("Battery", "%.2f V", batteryVoltage());
        telemetry.addData("Auto-Lock (G1 X)", "%s | Tag: %s",
                lockedOn ? "LOCKED" : (autoTrackActive ? "TRACKING" : "OFF"),
                trackedTag != null ? ("ID " + trackedTag.getFiducialId() + " tx=" + String.format("%.1f°", trackedTag.getTargetXDegrees())) : "NONE");
        telemetry.addData("Turret Pos", "%.3f (PWM: %s)", turretPosition, pwmStatus(turretHead));
        telemetry.addData("Turntable Enc", "pos=%d target=%d step=%d",
                turntable.getCurrentPosition(), turntableTargetTicks, TURNTABLE_25_DEG_TICKS);
        telemetry.addData("PD Gains (Fixed)", "kP=%.4f | kD=%.4f", TURRET_KP, TURRET_KD);
        telemetry.addData("Motors", "Fly=%.2f Turn=%.2f In1=%.2f In2=%.2f Kick=%.2f",
                flywheelPower, turntable.getPower(), intakePower, intake2Power, kickerPower);
        telemetry.update();
    }

    // ========================================
    // SHUTDOWN
    // ========================================

    private void stopAll() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
        intake.setPower(0);
        intake2.setPower(0);
        turntable.setPower(0);
        flywheel.setPower(0);
        kicker.setPower(0);
    }

    @Override
    public void stop() {
        stopAll();
        if (limelight != null) {
            limelight.stop();
        }
    }
}