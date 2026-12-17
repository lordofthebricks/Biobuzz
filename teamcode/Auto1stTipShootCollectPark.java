package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Hardware.COUNTS_PER_INCH;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

// From the 1st tip: shoot preloads, turn 180 (IMU), collect pollen in the garden, cross the field, park.
// Init: gamepad1 A = 5 s start delay, B = no delay. Negative distance = reverse; positive heading = CCW.
@Autonomous(name = "1st Tip Shoot-Collect-Park", group = "COMPETITION")
public class Auto1stTipShootCollectPark extends LinearOpMode {

    // ---------- Start delay ----------
    static final long START_DELAY_MS = 5000;

    // ---------- Turning (IMU) ----------
    static final double TURN_SPEED = 0.5;          // Max turn power. Tune on the field.
    static final double P_TURN_GAIN = 0.02;        // Larger = more responsive but less stable.
    static final double HEADING_THRESHOLD = 1.0;   // Degrees: how close counts as "on heading".
    static final double TURN_TIMEOUT_S = 3.0;

    // ---------- Catapult ----------
    static final int CATAPULT_SHOTS = 4;
    static final int CATAPULT_FIRE_TICKS = 2000;   // Encoder ticks for one firing cycle.
    static final long CATAPULT_PAUSE_MS = 325;     // Pause between shots.
    static final double CATAPULT_SHOT_TIMEOUT_S = 2.0;
    static final double CATAPULT_FEED_POWER = 0.8; // Intake power while firing.

    // ---------- Intake ----------
    static final double INTAKE_POWER = 0.7;

    // ---------- Ball counting (ball_sensor). Same thresholds as LedController. ----------
    static final int MAX_BALLS = 4;
    static final double BALL_DETECT_CM = 4.0;     // Ball counted when it reads closer than this...
    static final double BALL_CLEAR_CM = 6.0;      // ...and the counter re-arms once it reads farther than this.
    static final double BALL_DEBOUNCE_S = 0.15;   // Ignore re-triggers right after a count.

    // ---------- Strafing ----------
    static final double STRAFE_TIMEOUT_S = 4.0;

    // ---------- Parking (perimeter_sensor faces the positive-strafe side) ----------
    static final double PARK_WALL_STOP_IN = 3.0;  // Stop this far from the wall.
    static final double PARK_SLOW_ZONE_IN = 12.0; // Slow down once the wall is this close.
    static final double PARK_FAST_SPEED = 0.6;
    static final double PARK_SLOW_SPEED = 0.25;

    // ---------- Path distances (inches). Positive strafe = old strafeLeft() direction. ----------
    static final double SHOOT_POSITION_FORWARD_IN = 4;
    static final double GARDEN_STRAFE_IN = 58;
    static final double GARDEN_APPROACH_IN = 13;
    static final double FIRST_BACKOFF_IN = -1;
    static final double SECOND_PICK_STRAFE_IN = 3;
    static final double SECOND_PICK_FORWARD_IN = 4;
    static final double GARDEN_EXIT_IN = -10;
    static final double CROSS_ALIGN_STRAFE_IN = -13;
    static final double CROSS_FIELD_IN = -76;
    static final double PARK_STRAFE_IN = 25;      // Max park strafe; normally the wall sensor stops it first.

    private final Hardware robot = new Hardware(this);
    private final ElapsedTime matchTimer = new ElapsedTime(); // Time since start. Never reset mid-path.
    private final ElapsedTime moveTimer = new ElapsedTime();  // Timeout timer for individual moves.
    private final ElapsedTime ballDebounce = new ElapsedTime();

    private boolean addDelay = false;
    private int ballCount = 0;           // Balls collected since the catapult emptied the robot.
    private boolean ballPresent = false; // True while a ball is in front of ball_sensor.

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);

        // Init loop: choose the start delay.
        while (opModeInInit()) {
            if (gamepad1.a) addDelay = true;
            if (gamepad1.b) addDelay = false;

            telemetry.addData("Start delay", addDelay ? "YES (5 sec)" : "NO");
            telemetry.addData("Controls", "A = add delay, B = no delay");
            telemetry.update();
        }

        if (isStopRequested()) return;
        matchTimer.reset();

        // Make sure the robot is stationary with fresh encoders and a zeroed heading.
        setDriveMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.catapult.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.imu.resetYaw();

        if (addDelay) sleep(START_DELAY_MS);

        // ---- Shoot preloads ----
        driveStraight(0.6, SHOOT_POSITION_FORWARD_IN, 5);
        fireCatapult(CATAPULT_SHOTS);

        // ---- Turn around (clockwise, same direction as the old encoder turn) ----
        turnToHeading(-90);
        turnToHeading(-180);

        // ---- Go to the garden and collect pollen (intake stops at MAX_BALLS) ----
        strafe(0.9, GARDEN_STRAFE_IN);
        driveStraight(1.0, GARDEN_APPROACH_IN, 2);
        intakeUntilFull(INTAKE_POWER, 1.5);

        // Second grab: always drive it so the rest of the path lines up; intake only if not full.
        driveStraight(1.0, FIRST_BACKOFF_IN, 1);
        strafe(0.6, SECOND_PICK_STRAFE_IN);
        driveStraight(0.8, SECOND_PICK_FORWARD_IN, 1);
        intakeUntilFull(INTAKE_POWER, 1.0);

        // ---- Cross the field and park (wall sensor stops the park strafe) ----
        driveStraight(0.8, GARDEN_EXIT_IN, 2);
        strafe(1.0, CROSS_ALIGN_STRAFE_IN);
        driveStraight(0.8, CROSS_FIELD_IN, 5);
        strafeToWall(PARK_STRAFE_IN);

        telemetry.addData("Path", "Complete");
        telemetry.addData("Balls collected", "%d / %d", ballCount, MAX_BALLS);
        telemetry.addData("Wall distance (in)", "%.1f", wallDistanceInches());
        telemetry.addData("Match time (s)", "%.1f", matchTimer.seconds());
        telemetry.update();
    }

    // =====================================================================================
    // Driving
    // =====================================================================================

    /** Drive forward (positive) or backward (negative) the same distance on all four wheels. */
    private void driveStraight(double speed, double inches, double timeoutS) {
        encoderDrive(speed, inches, inches, inches, inches, timeoutS);
    }

    // Move each wheel a given distance using RUN_TO_POSITION.
    // Stops as soon as ANY wheel reaches its target (or on timeout).
    private void encoderDrive(double speed,
                              double leftFrontInches, double rightFrontInches,
                              double leftBackInches, double rightBackInches,
                              double timeoutS) {
        if (!opModeIsActive()) return;

        int lfTarget = robot.leftFront.getCurrentPosition() + inchesToCounts(leftFrontInches);
        int rfTarget = robot.rightFront.getCurrentPosition() + inchesToCounts(rightFrontInches);
        int lbTarget = robot.leftBack.getCurrentPosition() + inchesToCounts(leftBackInches);
        int rbTarget = robot.rightBack.getCurrentPosition() + inchesToCounts(rightBackInches);

        setDriveTargets(lfTarget, rfTarget, lbTarget, rbTarget);
        setDriveMode(DcMotor.RunMode.RUN_TO_POSITION);

        moveTimer.reset();
        setDrivePower(Math.abs(speed));

        while (opModeIsActive() && moveTimer.seconds() < timeoutS && allDriveMotorsBusy()) {
            telemetry.addData("Motion", "Drive");
            reportDrivePositions(lfTarget, rfTarget, lbTarget, rbTarget);
            telemetry.update();
        }

        stopAndReturnToEncoderMode();
        sleep(250); // Let the robot settle before the next move.
    }

    // Strafe sideways: positive = the direction the old strafeLeft() moved, negative = opposite.
    // Waits until ALL wheels reach their targets (or on timeout).
    private void strafe(double speed, double inches) {
        if (!opModeIsActive()) return;

        int[] t = startStrafe(speed, inches);
        while (opModeIsActive() && moveTimer.seconds() < STRAFE_TIMEOUT_S && anyDriveMotorBusy()) {
            telemetry.addData("Motion", "Strafe %.1f in", inches);
            reportDrivePositions(t[0], t[1], t[2], t[3]);
            telemetry.update();
        }

        stopAndReturnToEncoderMode();
    }

    // Park: strafe (positive direction) toward the wall, slowing near it, and stop PARK_WALL_STOP_IN away.
    // maxInches caps the move in case the sensor never sees the wall.
    private void strafeToWall(double maxInches) {
        if (!opModeIsActive()) return;

        int[] t = startStrafe(PARK_FAST_SPEED, maxInches);
        double wall = wallDistanceInches();
        while (opModeIsActive() && moveTimer.seconds() < STRAFE_TIMEOUT_S && anyDriveMotorBusy()
                && wall > PARK_WALL_STOP_IN) {
            setDrivePower(wall < PARK_SLOW_ZONE_IN ? PARK_SLOW_SPEED : PARK_FAST_SPEED);

            telemetry.addData("Motion", "Park: strafing to wall");
            telemetry.addData("Wall distance (in)", "%.1f (stop at %.1f)", wall, PARK_WALL_STOP_IN);
            reportDrivePositions(t[0], t[1], t[2], t[3]);
            telemetry.update();

            wall = wallDistanceInches();
        }

        stopAndReturnToEncoderMode();
    }

    // Set strafe targets, switch to RUN_TO_POSITION and start moving. Returns targets {LF, RF, LB, RB}.
    private int[] startStrafe(double speed, double inches) {
        int counts = inchesToCounts(inches);
        int[] t = {
                robot.leftFront.getCurrentPosition() + counts,
                robot.rightFront.getCurrentPosition() - counts,
                robot.leftBack.getCurrentPosition() - counts,
                robot.rightBack.getCurrentPosition() + counts};

        setDriveTargets(t[0], t[1], t[2], t[3]);
        setDriveMode(DcMotor.RunMode.RUN_TO_POSITION);
        moveTimer.reset();
        setDrivePower(Math.abs(speed));
        return t;
    }

    private double wallDistanceInches() {
        return robot.perimeter_sensor.getDistance(DistanceUnit.INCH);
    }

    // Turn in place to an absolute heading (degrees from start heading) using the IMU.
    // Proportional control: power = error * P_TURN_GAIN, clipped to TURN_SPEED.
    private void turnToHeading(double targetHeading) {
        if (!opModeIsActive()) return;

        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);
        moveTimer.reset();

        double error = headingError(targetHeading);
        while (opModeIsActive() && moveTimer.seconds() < TURN_TIMEOUT_S
                && Math.abs(error) > HEADING_THRESHOLD) {
            double turn = Range.clip(error * P_TURN_GAIN, -TURN_SPEED, TURN_SPEED);
            setTurnPower(turn);

            telemetry.addData("Motion", "Turning");
            telemetry.addData("Heading target / actual", "%.1f / %.1f", targetHeading, getHeading());
            telemetry.addData("Error / power", "%.1f / %.2f", error, turn);
            telemetry.update();

            error = headingError(targetHeading);
        }

        setDrivePower(0);
        sleep(250); // Let the robot settle before the next move.
    }

    /** Positive turn = counter-clockwise (left wheels backward, right wheels forward). */
    private void setTurnPower(double turn) {
        robot.leftFront.setPower(-turn);
        robot.leftBack.setPower(-turn);
        robot.rightFront.setPower(turn);
        robot.rightBack.setPower(turn);
    }

    private double getHeading() {
        return robot.imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    /** Target minus current heading, normalized to (-180, 180]. */
    private double headingError(double targetHeading) {
        double error = targetHeading - getHeading();
        while (error > 180) error -= 360;
        while (error <= -180) error += 360;
        return error;
    }

    // =====================================================================================
    // Mechanisms
    // =====================================================================================

    /** Fire the catapult the given number of times, running the intake to feed while firing. */
    private void fireCatapult(int shots) {
        robot.intake1.setPower(CATAPULT_FEED_POWER);

        for (int i = 0; i < shots && opModeIsActive(); i++) {
            robot.catapult.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            robot.catapult.setTargetPosition(CATAPULT_FIRE_TICKS);
            robot.catapult.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            robot.catapult.setPower(1.0); // Sign is ignored in RUN_TO_POSITION.

            moveTimer.reset();
            while (opModeIsActive() && robot.catapult.isBusy()
                    && moveTimer.seconds() < CATAPULT_SHOT_TIMEOUT_S) {
                telemetry.addData("Catapult shot", "%d of %d", i + 1, shots);
                telemetry.addData("Catapult position", robot.catapult.getCurrentPosition());
                telemetry.update();
            }

            robot.catapult.setPower(0);
            sleep(CATAPULT_PAUSE_MS);
        }

        robot.catapult.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.catapult.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.intake1.setPower(0);
    }

    // Run the intake until MAX_BALLS are counted or time runs out. Does nothing if already full.
    private void intakeUntilFull(double power, double seconds) {
        if (!opModeIsActive() || ballCount >= MAX_BALLS) return;

        robot.intake1.setPower(power);
        moveTimer.reset();
        while (opModeIsActive() && moveTimer.seconds() < seconds && ballCount < MAX_BALLS) {
            updateBallCount();
            telemetry.addData("Balls", "%d / %d", ballCount, MAX_BALLS);
            telemetry.addData("Intake", "%.1f s left", seconds - moveTimer.seconds());
            telemetry.update();
        }
        robot.intake1.setPower(0);
    }

    // Count each ball once as it passes ball_sensor: count on arrival, re-arm once the path is clear.
    private void updateBallCount() {
        double cm = robot.ballSensor.getDistance(DistanceUnit.CM);
        if (!ballPresent && cm < BALL_DETECT_CM && ballDebounce.seconds() > BALL_DEBOUNCE_S) {
            ballPresent = true;
            ballCount++;
            ballDebounce.reset();
        } else if (ballPresent && cm > BALL_CLEAR_CM) {
            ballPresent = false;
        }
    }

    // =====================================================================================
    // Drive motor helpers
    // =====================================================================================

    private int inchesToCounts(double inches) {
        return (int) Math.round(inches * COUNTS_PER_INCH);
    }

    private void setDriveMode(DcMotor.RunMode mode) {
        robot.leftFront.setMode(mode);
        robot.rightFront.setMode(mode);
        robot.leftBack.setMode(mode);
        robot.rightBack.setMode(mode);
    }

    private void setDrivePower(double power) {
        robot.leftFront.setPower(power);
        robot.rightFront.setPower(power);
        robot.leftBack.setPower(power);
        robot.rightBack.setPower(power);
    }

    private void setDriveTargets(int lf, int rf, int lb, int rb) {
        robot.leftFront.setTargetPosition(lf);
        robot.rightFront.setTargetPosition(rf);
        robot.leftBack.setTargetPosition(lb);
        robot.rightBack.setTargetPosition(rb);
    }

    private boolean allDriveMotorsBusy() {
        return robot.leftFront.isBusy() && robot.rightFront.isBusy()
                && robot.leftBack.isBusy() && robot.rightBack.isBusy();
    }

    private boolean anyDriveMotorBusy() {
        return robot.leftFront.isBusy() || robot.rightFront.isBusy()
                || robot.leftBack.isBusy() || robot.rightBack.isBusy();
    }

    private void stopAndReturnToEncoderMode() {
        setDrivePower(0);
        setDriveMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void reportDrivePositions(int lfTarget, int rfTarget, int lbTarget, int rbTarget) {
        telemetry.addData("Target  LF:RF:LB:RB", "%7d :%7d :%7d :%7d",
                lfTarget, rfTarget, lbTarget, rbTarget);
        telemetry.addData("Current LF:RF:LB:RB", "%7d :%7d :%7d :%7d",
                robot.leftFront.getCurrentPosition(), robot.rightFront.getCurrentPosition(),
                robot.leftBack.getCurrentPosition(), robot.rightBack.getCurrentPosition());
    }
}
