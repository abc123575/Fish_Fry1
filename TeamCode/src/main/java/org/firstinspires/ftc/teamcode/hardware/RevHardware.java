package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.LED;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;

/**
 * Optional REV hardware map for BIOBUZZ. Drive motors are required; everything
 * else is loaded with tryGet so unused ports do not crash init.
 *
 * Configure these names on the Control Hub / Expansion Hub / Servo Hub:
 *   frontLeft, frontRight, backLeft, backRight
 *   imu
 *   intake, lift
 *   claw
 *   sparkMini
 *   sensor_color, sensor_distance, sensor_touch
 *   blinkin
 *   led_red, led_green
 *   webcam1
 */
public class RevHardware {

    public final HardwareMap hardwareMap;
    public final List<LynxModule> hubs;
    public final VoltageSensor battery;

    public final DcMotorEx frontLeft;
    public final DcMotorEx frontRight;
    public final DcMotorEx backLeft;
    public final DcMotorEx backRight;

    public final DcMotorEx intake;
    public final DcMotorEx lift;

    public final Servo claw;
    public final ServoImplEx clawEx;
    public final CRServo sparkMini;

    public final IMU imu;
    public final NormalizedColorSensor color;
    public final ColorSensor colorRaw;
    public final DistanceSensor distance;
    public final TouchSensor touch;
    public final RevBlinkinLedDriver blinkin;
    public final LED ledRed;
    public final LED ledGreen;
    public final WebcamName webcam;

    public RevHardware(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        this.hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        this.battery = hardwareMap.voltageSensor.iterator().next();

        this.frontLeft = motor("frontLeft", DcMotorSimple.Direction.REVERSE);
        this.frontRight = motor("frontRight", DcMotorSimple.Direction.FORWARD);
        this.backLeft = motor("backLeft", DcMotorSimple.Direction.REVERSE);
        this.backRight = motor("backRight", DcMotorSimple.Direction.FORWARD);

        this.intake = optionalMotor("intake");
        this.lift = optionalMotor("lift");

        this.claw = hardwareMap.tryGet(Servo.class, "claw");
        this.clawEx = hardwareMap.tryGet(ServoImplEx.class, "claw");
        this.sparkMini = hardwareMap.tryGet(CRServo.class, "sparkMini");

        this.imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
            )));
        }

        this.color = hardwareMap.tryGet(NormalizedColorSensor.class, "sensor_color");
        this.colorRaw = hardwareMap.tryGet(ColorSensor.class, "sensor_color");
        this.distance = hardwareMap.tryGet(DistanceSensor.class, "sensor_distance");
        this.touch = hardwareMap.tryGet(TouchSensor.class, "sensor_touch");
        this.blinkin = hardwareMap.tryGet(RevBlinkinLedDriver.class, "blinkin");
        this.ledRed = hardwareMap.tryGet(LED.class, "led_red");
        this.ledGreen = hardwareMap.tryGet(LED.class, "led_green");
        this.webcam = hardwareMap.tryGet(WebcamName.class, "webcam1");
    }

    public void drive(double forward, double strafe, double turn) {
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;
        double max = Math.max(1.0, Math.max(Math.abs(fl), Math.max(Math.abs(fr), Math.max(Math.abs(bl), Math.abs(br)))));
        frontLeft.setPower(fl / max);
        frontRight.setPower(fr / max);
        backLeft.setPower(bl / max);
        backRight.setPower(br / max);
    }

    public void stopDrive() {
        drive(0, 0, 0);
    }

    public YawPitchRollAngles orientation() {
        return imu == null ? null : imu.getRobotYawPitchRollAngles();
    }

    public double headingDegrees() {
        YawPitchRollAngles angles = orientation();
        return angles == null ? 0 : angles.getYaw(AngleUnit.DEGREES);
    }

    public double batteryVolts() {
        return battery.getVoltage();
    }

    public Double distanceInches() {
        return distance == null ? null : distance.getDistance(DistanceUnit.INCH);
    }

    private DcMotorEx motor(String name, DcMotorSimple.Direction direction) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return motor;
    }

    private DcMotorEx optionalMotor(String name) {
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
        if (motor == null) {
            return null;
        }
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return motor;
    }
}
