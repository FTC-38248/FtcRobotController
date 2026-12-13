package org.firstinspires.ftc.teamcode.Mechanisms;


import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * ============================================================================
 * REV HARDWARE IMPLEMENTATION (MecanumDriveIORev)
 * ============================================================================
 *
 * WHAT THIS FILE DOES:
 * Translates MecanumDrive.java's generic wheel power commands and IMU queries
 * into REV Control Hub motor and onboard IMU calls.
 *
 * LIFECYCLE & MAINTENANCE GUIDE:
 * - KEEP THIS FILE if the drivetrain motors and IMU are on a REV Control Hub.
 * - REPLACE / ARCHIVE THIS FILE if the team migrates to another control system
 *   (e.g., Systemcore / WPILib):
 *     1. Create a new class (e.g., `MecanumDriveIOSystemcore implements MecanumDriveIO`).
 *     2. Map the 4 drive actuators and the new onboard IMU yaw/yaw-rate getters.
 *     3. Update your OpMode setup line from `new MecanumDrive(new MecanumDriveIORev(hardwareMap))`
 *        to `new MecanumDrive(new MecanumDriveIOSystemcore())`.
 *     4. Delete or archive this file once REV hubs are no longer used.
 *
 * TROUBLESHOOTING WIRING & MECHANICAL CHANGES:
 * If a wheel spins backward, the robot crabs diagonally instead of strafing sideways,
 * or field-centric driving drifts/rotates unexpectedly after remounting the Control Hub,
 * check the lines marked [HARDWARE CHECK] below.
 * ============================================================================
 */
public class MecanumDriveIORev implements MecanumDriveIO {
    private final DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    private final IMU imu;

    // [HARDWARE CHECK 5]: Wheel & motor encoder constants for distance conversion.
    // 537.7 = goBILDA 5203 312 RPM motor; 3.937 in = 100mm mecanum wheel.
    private static final double COUNTS_PER_MOTOR_REV = 537.7;
    private static final double DRIVE_GEAR_REDUCTION = 1.0;
    private static final double WHEEL_DIAMETER_INCHES = 3.937;
    private static final double COUNTS_PER_INCH =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * Math.PI);

    // Offset tracking so we can reset distances without changing motor RunMode
    private final int[] encoderOffsets = new int[4];

    public MecanumDriveIORev(HardwareMap hardwareMap) {
        // [HARDWARE CHECK 1]: Device names MUST match the Driver Station config file exactly.
        frontLeftMotor = hardwareMap.get(DcMotor.class, "front_left_motor");
        frontRightMotor = hardwareMap.get(DcMotor.class, "front_right_motor");
        backLeftMotor = hardwareMap.get(DcMotor.class, "back_left_motor");
        backRightMotor = hardwareMap.get(DcMotor.class, "back_right_motor");

        // [HARDWARE CHECK 2]: Motor directions.
        // Standard bevel-gear drivetrains invert one side (Left = REVERSE, Right = FORWARD)
        // so that positive power (+1.0) drives every wheel forward.
        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);

        // [HARDWARE CHECK 3]: RUN_USING_ENCODER uses REV's built-in velocity PID on each wheel
        // so all 4 wheels spin at matching speeds during straight driving and strafing.
        // NOTE: Requires all 4 motor encoder cables to be plugged in!
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // BRAKE prevents the robot from coasting/sliding when sticks are released
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // [HARDWARE CHECK 4]: Control Hub physical mounting orientation.
        // If the Control Hub is ever remounted or rotated on the chassis, update LogoFacingDirection
        // and UsbFacingDirection to match its new physical orientation!
        // if the robot is spinning or behaving weird without touching the controller and already
        //  correctly matching the imu then check if it stick drift in telemetry
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD
                )
        );
        imu.initialize(parameters);
    }

    @Override
    public void setWheelPowers(double frontLeft, double frontRight, double backLeft, double backRight) {
        frontLeftMotor.setPower(frontLeft);
        frontRightMotor.setPower(frontRight);
        backLeftMotor.setPower(backLeft);
        backRightMotor.setPower(backRight);
    }

    @Override
    public double getHeadingRadians() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    @Override
    public double getYawRateRadPerSec() {
        return imu.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;
    }

    @Override
    public void resetYaw() {
        imu.resetYaw();
    }

    @Override
    public void resetWheelEncoders() {
        encoderOffsets[0] = frontLeftMotor.getCurrentPosition();
        encoderOffsets[1] = frontRightMotor.getCurrentPosition();
        encoderOffsets[2] = backLeftMotor.getCurrentPosition();
        encoderOffsets[3] = backRightMotor.getCurrentPosition();
    }

    @Override
    public double[] getWheelDistancesInches() {
        return new double[] {
                (frontLeftMotor.getCurrentPosition() - encoderOffsets[0]) / COUNTS_PER_INCH,
                (frontRightMotor.getCurrentPosition() - encoderOffsets[1]) / COUNTS_PER_INCH,
                (backLeftMotor.getCurrentPosition() - encoderOffsets[2]) / COUNTS_PER_INCH,
                (backRightMotor.getCurrentPosition() - encoderOffsets[3]) / COUNTS_PER_INCH
        };
    }


}
