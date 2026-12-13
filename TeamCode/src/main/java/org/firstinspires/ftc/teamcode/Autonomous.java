package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Mechanisms.Intake;
import org.firstinspires.ftc.teamcode.Mechanisms.IntakeIORev;
import org.firstinspires.ftc.teamcode.Mechanisms.MecanumDrive;
import org.firstinspires.ftc.teamcode.Mechanisms.MecanumDriveIORev;
import org.firstinspires.ftc.teamcode.Mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.Mechanisms.ShooterIORev;

/**
 * AUTONOMOUS OPMODE (Drive, Strafe, Turn, and Launch Preloads)
 *
 * HOW THIS FILE WORKS:
 * - Runs completely autonomously during the 30-second Autonomous period (NO gamepad
 *   inputs are read here—keep hands off controllers once Play is pressed!).
 * - Talks ONLY to our hardware-independent subsystem classes (`MecanumDrive`,
 *   `Shooter`, `Intake`) by injecting their REV hardware implementations (`*IORev`),
 *   making future control system migrations painless.
 * - Uses Proportional Slow-Down (P-control) on all movements: the robot moves fast
 *   when far from its target and smoothly slows down as `remaining` distance or
 *   angle shrinks, preventing wheel slip and overshooting.
 *
 * QUICK TROUBLESHOOTING GUIDE (AFTER ROBOT REBUILDS OR REWIRING):
 * - Robot drives half or double the commanded inches?
 *     -> Check wheel diameter & motor gear ratio (`COUNTS_PER_INCH`) in MecanumDriveIORev.java.
 * - Robot spins in circles instead of driving straight?
 *     -> One side's motor direction is inverted or left/right motor wires are swapped in MecanumDriveIORev.java.
 * - Robot moves diagonally instead of strafing sideways?
 *     -> Check wheel roller X-pattern orientation on the robot and motor port mapping in MecanumDriveIORev.java.
 * - Robot never stops moving until the safety timeout runs out?
 *     -> An encoder wire is unplugged or loose! Check `Remaining (in)` on Driver Station telemetry.
 * - Flywheel spins at 100% speed endlessly in `shootPreloads()` without feeding?
 *     -> Check `Target / Actual RPM` on telemetry. If `Actual RPM` stays at 0.0 while spinning,
 *        the shooter's 4-pin encoder cable is unplugged or loose (see ShooterIORev.java).
 */
@com.qualcomm.robotcore.eventloop.opmode.Autonomous(name = "Autonomous", group = "Autonomous")
public class Autonomous extends LinearOpMode {

    // TUNABLE MOVEMENT & STOPPING CONSTANTS

    // Minimum motor power (0.0 to 1.0) applied right before reaching a linear target.
    // Why needed: Below ~0.18–0.22 power, motor friction stalls the robot before `remaining` hits 0.
    // -> Used in: driveInches() and strafeInches() inside the `speed` calculation.
    // -> Tune tip: Raise if the robot stops 1–2 inches short; lower if it bumps past the target.
    private static final double MIN_DRIVE_SPEED = 0.20;

    // Minimum rotational power (0.0 to 1.0) applied during the final degrees of a turn.
    // -> Used in: turnToHeading() inside the `turnSpeed` calculation.
    // -> Tune tip: Raise if the robot stops a few degrees short of the target angle.
    private static final double MIN_TURN_SPEED = 0.18;

    // Proportional slow-down gain for straight driving & strafing (power per inch remaining).
    // Example: At 10 inches remaining, 10 * 0.08 = 0.80 power; at 3 inches remaining, 3 * 0.08 = 0.24 power.
    // -> Used in: driveInches() and strafeInches() inside the `speed` calculation.
    private static final double DRIVE_KP = 0.08;

    // Proportional slow-down gain for turning (power per degree of angle error remaining).
    // Example: At 40 degrees off target, 40 * 0.015 = 0.60 power; at 10 degrees off, 10 * 0.015 = 0.15 power.
    // -> Used in: turnToHeading() inside the `turnSpeed` calculation.
    // -> Tune tip: Lower if the robot wiggles back and forth past the target angle; raise if turning feels sluggish.
    private static final double TURN_KP = 0.015;

    // Stopping window for linear movements (inches). Once within +-0.5 in, the robot considers the move done.
    // -> Used in: driveInches() and strafeInches() at the `if (Math.abs(remaining) <= DRIVE_TOLERANCE_INCHES)` check.
    private static final double DRIVE_TOLERANCE_INCHES = 0.5;

    // Stopping window for turns (degrees). Once within +-1.5 deg, the robot considers the turn done.
    // -> Used in: turnToHeading() at the `if (Math.abs(error) <= TURN_TOLERANCE_DEG)` check.
    private static final double TURN_TOLERANCE_DEG = 1.5;

    // Sideways friction/slip compensation factor for mecanum wheels.
    // Why needed: Mecanum rollers naturally slip slightly sideways (~10–15%) compared to forward driving,
    // so commanding 20 inches of strafe often only moves ~17.8 inches unless multiplied by ~1.12.
    // -> Used in: strafeInches() to scale `targetInches` into `adjustedTarget`.
    // -> Tune tip: Command `strafeInches(24.0, ...)` and measure with a tape measure. If it moves 22 in, raise to 1.20.
    private static final double STRAFE_MULTIPLIER = 1.12;

    // TUNABLE SHOOTING CONSTANTS FOR AUTONOMOUS

    // Acceptable flywheel speed error (RPM) before feeding preloaded game pieces into the shooter.
    // -> Used in: shootPreloads() at `shooter.isAtSpeed(RPM_TOLERANCE)`.
    // -> Tune tip: Lower (e.g., 40.0) for tighter shot accuracy; raise (e.g., 100.0) if spin-up takes too long.
    private static final double RPM_TOLERANCE = 75.0; // Fire once flywheel is within +-75 RPM of target

    // How long (in seconds) to run the transfer/intake rollers once the flywheel reaches target speed.
    // -> Used in: runOpMode() when calling `shootPreloads(FEED_TIME_SEC, ...)`.
    // -> Tune tip: Adjust so all preloaded game pieces finish launching cleanly without wasting extra time.
    private static final double FEED_TIME_SEC = 2.0;  // Seconds to run middle intake to feed all preloads

    // SUBSYSTEM INSTANCES (Initialized inside runOpMode() once hardwareMap is ready)
    private MecanumDrive drive;
    private Shooter shooter;
    private Intake intake;

    @Override
    public void runOpMode() {
        // Inject REV hardware implementations into each hardware-independent subsystem
        drive = new MecanumDrive(new MecanumDriveIORev(hardwareMap));
        shooter = new Shooter(new ShooterIORev(hardwareMap));
        intake = new Intake(new IntakeIORev(hardwareMap));


        telemetry.addLine("Ready For Autonomous");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {

            // autonomous path (Edit distances, speeds & angles here)

            // Drive forward by desired inches at desired max speed (5s safety timeout)
            //If you want to drive backwards set inches to negative just add it as another driveInches
            // Strafe right by desired inches (+ = right, - = left)
            // Turn to desired degrees (+ = counterclockwise/left, - = clockwise/right)
            shootPreloads(5.0, 8.0);
            driveInches(-25.0, 0.6, 5.0);
            strafeInches(28.0,0.6, 5.0);
            driveInches(-70.0, 0.6, 7.0);
            strafeInches(23.0, 0.6, 7.0);

        }
    }

    /**
     * Drives straight forward (+targetInches) or backward (-targetInches) while using
     * MecanumDrive's IMU heading hod so the robot stays on a straight line.
     *
     * @param targetInches Distance to travel in inches (+ = forward, - = backward).
     * @param maxSpeed     Maximum motor power cap (0.0 to 1.0).
     * @param timeoutSec   Safety timer in seconds so the robot never gets stuck if blocked.
     */
    public void driveInches(double targetInches, double maxSpeed, double timeoutSec) {
        drive.resetEncoders();
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < timeoutSec) {
            // Distance left to travel (shrinks toward 0 as the robot moves)
            double remaining = targetInches - drive.getForwardInches();

            // stop check: Exit loop once within DRIVE_TOLERANCE_INCHES (0.5 in) of target
            if (Math.abs(remaining) <= DRIVE_TOLERANCE_INCHES) {
                break;
            }

            // speed calculation: Uses DRIVE_KP to slow down smoothly as `remaining` approaches 0,
            // clamped between MIN_DRIVE_SPEED (so it doesn't stall) and maxSpeed (so it stays controlled).
            double speed = Math.max(MIN_DRIVE_SPEED, Math.min(Math.abs(maxSpeed), Math.abs(remaining) * DRIVE_KP));

            double forwardPower = Math.copySign(speed, remaining); // Applies + or - direction automatically

            // troubleshooting: If the robot weaves violently left/right while driving straight,
            // check IMU mounting orientation in MecanumDriveIORev.java or lower kP in MecanumDrive.java.
            drive.driveRobotCentricWithHeadingHold(forwardPower, 0.0, 0.0);

            // telemetry: If `Remaining (in)` never changes while wheels spin, check encoder cables!
            telemetry.addData("Auto Step", "Drive Straight");
            telemetry.addData("Target / Traveled (in)", "%.1f / %.1f", targetInches, drive.getForwardInches());
            telemetry.addData("Remaining (in)", "%.1f", remaining);
            telemetry.update();
        }
        drive.stop();
    }

    /**
     * Strafes sideways right (+targetInches) or left (-targetInches) while holding heading steady.
     *
     * @param targetInches Distance to strafe in inches (+ = right, - = left).
     * @param maxSpeed     Maximum motor power cap (0.0 to 1.0).
     * @param timeoutSec   Safety timer in seconds.
     */
    public void strafeInches(double targetInches, double maxSpeed, double timeoutSec) {
        drive.resetEncoders();

        // Apply STRAFE_MULTIPLIER to compensate for sideways mecanum roller slip
        double adjustedTarget = targetInches * STRAFE_MULTIPLIER;
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < timeoutSec) {
            double remaining = adjustedTarget - drive.getStrafeInches();

            // stop check: Exit loop once within DRIVE_TOLERANCE_INCHES of target
            if (Math.abs(remaining) <= DRIVE_TOLERANCE_INCHES) {
                break;
            }

            // speed calculation: Uses DRIVE_KP, MIN_DRIVE_SPEED, and maxSpeed (same smooth ramp as driving)
            double speed = Math.max(MIN_DRIVE_SPEED, Math.min(Math.abs(maxSpeed), Math.abs(remaining) * DRIVE_KP));

            double strafePower = Math.copySign(speed, remaining); // Applies + or - direction automatically

            // troubleshooting: If the robot weaves violently left/right while driving straight,
            // check IMU mounting orientation in MecanumDriveIORev.java or lower kP in MecanumDrive.java.
            drive.driveRobotCentricWithHeadingHold(0.0, strafePower, 0.0);

            // telemetry: If `Remaining (in)` never changes while wheels spin, check encoder cables!
            telemetry.addData("Auto Step", "Strafe");
            telemetry.addData("Target / Traveled (in)", "%.1f / %.1f", adjustedTarget, drive.getStrafeInches());
            telemetry.addData("Remaining (in)", "%.1f", remaining);
            telemetry.update();
        }
        drive.stop();
    }

    /**
     * Turns smoothly in place to an exact field heading in degrees.
     * Note: targetDegrees is an absolute angle relative to the robot's starting orientation (0°),
     * NOT a relative turn amount.
     *
     * @param targetDegrees Desired field angle in degrees (+ = counterclockwise/left, - = clockwise/right).
     * @param maxSpeed      Maximum rotational power cap (0.0 to 1.0).
     * @param timeoutSec    Safety timer in seconds.
     */
    public void turnToHeading(double targetDegrees, double maxSpeed, double timeoutSec) {
        ElapsedTime timer = new ElapsedTime();

        while(opModeIsActive() && timer.seconds() < timeoutSec) {
            // Wrap angle error to [-180, +180] so the robot always takes the shortest turn direction
            double error = wrapDegrees(targetDegrees - drive.getHeadingDegrees());

            // stop check: Exit loop once within TURN_TOLERANCE_DEG of target angle
            if (Math.abs(error) <= TURN_TOLERANCE_DEG) {
                break;
            }

            // turn speed calculation: Uses TURN_KP to slow down smoothly as `error` approaches 0,
            // clamped between MIN_TURN_SPEED (so it doesn't stall) and maxSpeed (so it stays controlled).
            double turnSpeed = Math.max(MIN_TURN_SPEED, Math.min(Math.abs(maxSpeed), Math.abs(error) * TURN_KP));

            double rx = Math.copySign(turnSpeed, error); // Applies + or - direction automatically

            // troubleshooting: Call drive() directly (NOT driveRobotCentricWithHeadingHold) so
            // heading hold doesn't fight our intentional rotation! If the robot spins endlessly in circles,
            // check IMU orientation in MecanumDriveIORev.java or invert rx sign.
            drive.driveRobotCentricWithHeadingHold(0.0, 0.0, rx);

            telemetry.addData("Auto Step", "Turn");
            telemetry.addData("Target / Current (deg)", "%.1f / %.1f", targetDegrees, drive.getHeadingDegrees());
            telemetry.addData("Error (deg)", "%.1f", error);
            telemetry.update();
        }
        drive.stop();
    }

    /**
     * Wraps any angle in degrees into the [-180, +180] range so turns always take the shortest path.
     * -> Used in: turnToHeading()
     */
    private double wrapDegrees(double degrees) {
        while (degrees > 180.0) degrees -= 360.0;
        while (degrees < -180.0) degrees += 360.0;
        return degrees;
    }

    /**
     * Spins up the flywheel to PRESET_1_RPM, waits until it reaches speed within RPM_TOLERANCE,
     * and runs the intake/transfer rollers to launch preloaded game pieces.
     *
     * @param feedDurationSec How long (in seconds) to run the transfer roller once at speed.
     * @param maxTimeoutSec   Safety timer in seconds so the robot never gets stuck if an encoder fails.
     */
    public void shootPreloads(double feedDurationSec, double maxTimeoutSec) {
        ElapsedTime totalTimer = new ElapsedTime();
        ElapsedTime feedTimer = new ElapsedTime();
        boolean startedFeeding = false;

        while (opModeIsActive() && totalTimer.seconds() < maxTimeoutSec) {
            // Continuously update flywheel PID + Feedforward loop every cycle
            // (lowerPresetButton = true -> PRESET_1_RPM, higherPresetButton = false, stopButton =
            shooter.runShooter(false, true, false);

            // Wait until flywheel reaches target RPM (+-RPM_TOLERANCE) before feeding
            if (!startedFeeding && shooter.isAtSpeed(RPM_TOLERANCE)) {
                startedFeeding = true;
                feedTimer.reset();
            }

            //  Once at speed, feed preloaded pieces into the flywheel for feedDurationSec
            if (startedFeeding) {
                // intakeOnly=false, bothButton=true, ejectButton=false, canFeedShooter=true
                intake.update(false,true,false, true);

                if (feedTimer.seconds() >= feedDurationSec) {
                    break;
                }
            } else {
                // Keep intake/transfer stopped while flywheel is still spinning up
                intake.stop();
            }

            telemetry.addData("Auto Step", startedFeeding ? "Feeding & Shooting" : "Spinning Up Flywheel");
            telemetry.addData("Target / Actual RPM", "%.0f / %.0f", shooter.getTargetRPM(), shooter.getCurrentRPM());
            telemetry.update();
        }
        // Safely stop both shooter and intake when finished
        intake.stop();
        shooter.stop();
    }
}
