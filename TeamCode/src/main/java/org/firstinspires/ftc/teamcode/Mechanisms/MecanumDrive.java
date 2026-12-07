package org.firstinspires.ftc.teamcode.Mechanisms;
import com.acmerobotics.dashboard.config.Config;


/**
 * Pure Java Mecanum Drivetrain controller (Field-Centric, Robot-Centric, and Heading Hold).
 * Contains ZERO REV hardware imports—ready for any control system or simulation.
 */
@Config
public class MecanumDrive {

    private final MecanumDriveIO io;

    // Proportional gain for automatic straight-line heading hold (multiplies radians of error).
    // -> Used in: updateHeadingHold()
    public static double kP = 1.0;


    // Minimum angular error (radians) before heading hold applies correction (~1.15 degrees).
    // -> Used in: updateHeadingHold()
    private static final double HEADING_TOLERANCE = 0.02;

    // Max rotational speed (rad/s) where robot is considered "stopped spinning" after releasing turn stick.
    // -> Used in: updateHeadingHold()
    private static final double ANGULAR_VELOCITY_THRESHOLD = 0.05;

    // Small heading deadband so tiny angle jitter doesn't cause micro-corrections.
    private double targetHeading = 0.0;
    private double currentHeadingError = 0.0;
    private boolean isTurning = false;

    public MecanumDrive(MecanumDriveIO io) {
        this.io = io;
        resetHeading();
    }

    public void resetHeading() {
        io.resetYaw();
        targetHeading = 0.0;
    }

    public double getHeading() {
        return io.getHeadingRadians();
    }

    public double getHeadingDegrees() {
        return Math.toDegrees(getHeading());
    }

    public double getHeadingErrorDegrees() {
        return Math.toDegrees(currentHeadingError);
    }

    public double getTargetHeadingDegrees() {
        return Math.toDegrees(targetHeading);
    }

    /**
     * Core mecanum wheel mixing math with proportional normalization so no wheel exceeds +-1.0.
     */
    public void drive(double y, double x, double rx) {
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

        double frontLeftPower = (y + x + rx) / denominator;
        double backLeftPower = (y - x + rx) / denominator;
        double frontRightPower = (y - x - rx) / denominator;
        double backRightPower = (y + x - rx) / denominator;

        io.setWheelPowers(frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }

    /**
            * Field-Centric drive WITHOUT heading hold (2D rotation matrix rotates joystick by -botHeading).
            */
    public void driveFieldCentric(double y, double x, double rx) {
        double botHeading = getHeading();
        double cosAngle = Math.cos(-botHeading);
        double sinAngle = Math.sin(-botHeading);

        double rotX = x * cosAngle - y * sinAngle;
        double rotY = x * sinAngle + y * cosAngle;

        drive(rotY, rotX, rx);
    }

    /**
     * Field-Centric drive WITH automatic heading hold.
     */
    public void driveFieldCentricWithHeadingHold(double y, double x, double rx) {
        double botHeading = getHeading();
        double cosAngle = Math.cos(-botHeading);
        double sinAngle = Math.sin(-botHeading);

        double rotX = x * cosAngle - y * sinAngle;
        double rotY = x * sinAngle + y * cosAngle;

        double finalRx = updateHeadingHold(rx, botHeading);
        drive(rotY, rotX, finalRx);
    }

    /**
     * Robot-Centric drive WITH automatic heading hold.
     */
    public void driveRobotCentricWithHeadingHold(double y, double x, double rx) {
        double botHeading = getHeading();
        double finalRx = updateHeadingHold(rx, botHeading);
        drive(y, x, finalRx);
    }

    /**
     * Computes corrective turn power (`rx`) to maintain `targetHeading` when driver isn't turning.
     */
    private double updateHeadingHold(double rx, double currentHeading) {
        double currentAngularVelocity = io.getYawRateRadPerSec();

        if (Math.abs(rx) > 0.01) {
            isTurning = true;
            targetHeading = currentHeading;
            currentHeadingError = 0.0;
            return rx;
        }

        if (isTurning) {
            if (Math.abs(currentAngularVelocity) < ANGULAR_VELOCITY_THRESHOLD) {
                isTurning = false;
                targetHeading = currentHeading;
            } else {
                targetHeading = currentHeading;
                currentHeadingError = 0.0;
                return 0.0;
            }
        }

        // atan2(sin(diff), cos(diff)) wraps angle error cleanly across the +-PI (-180/+180 deg) boundary
        double diff = targetHeading - currentHeading;
        currentHeadingError = Math.atan2(Math.sin(diff), Math.cos(diff));

        if (Math.abs(currentHeadingError) > HEADING_TOLERANCE) {
            double correction = -kP * currentHeadingError;
            return Math.max(-0.5, Math.min(0.5, correction));
        }

        return 0.0;
    }

    public void resetEncoders() {
        io.resetWheelEncoders();
    }

    /**
     * Average forward/backward distance traveled across all 4 wheels (inches).
     */
    public double getForwardInches() {
        double[] d = io.getWheelDistancesInches();
        return (d[0] + d[1] + d[2] + d[3]) / 4.0;
    }

    /**
     * Average sideways strafe distance traveled across all 4 wheels (inches).
     * For mecanum wheels: FrontLeft & BackRight move (+), FrontRight & BackLeft move (-).
     */
    public double getStrafeInches() {
        double[] d = io.getWheelDistancesInches();
        return (d[0] - d[1] - d[2] + d[3]) / 4.0;
    }

    public void stop() {
        drive(0, 0, 0);
    }
}