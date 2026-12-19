package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Hardware.COUNTS_PER_INCH;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

// Shared base for Biobuzz autos: init + start-delay selection, driving, IMU turns, catapult, intake, wall parking.
// Each auto extends this and only implements runPath(). Not an OpMode itself (no @Autonomous).
public abstract class BiobuzzAutoBase extends LinearOpMode {

    // ---------- Timing ----------
    static final long START_DELAY_MS = 5000;
    static final double AUTO_LENGTH_S = 30.0;      // Length of the autonomous period.
    static final long SETTLE_MS = 100;             // Pause after each drive/turn so the robot settles.

    // ---------- Turning (IMU) ----------
    static final double TURN_SPEED = 0.5;          // Max turn power. Tune on the field.
    static final double P_TURN_GAIN = 0.02;        // Larger = more responsive but less stable.
    static final double HEADING_THRESHOLD = 1.0;   // Degrees: how close counts as "on heading".
    static final double TURN_TIMEOUT_S = 3.0;

    // ---------- Catapult ----------
    static final int CATAPULT_FIRE_TICKS = 2000;   // Encoder ticks for one firing cycle.
    static final double CATAPULT_SHOT_TIMEOUT_S = 2.0;

    // ---------- Ball counting (ball_sensor). Same thresholds as LedController. ----------
    static final int MAX_BALLS = 4;
    static final double BALL_DETECT_CM = 4.0;      // Ball counted when it reads closer than this...
    static final double BALL_CLEAR_CM = 6.0;       // ...and the counter re-arms once it reads farther than this.
    static final double BALL_DEBOUNCE_S = 0.15;    // Ignore re-triggers right after a count.

    // ---------- Strafing ----------
    static final double STRAFE_TIMEOUT_S = 4.0;

    // ---------- Wall strafes (perimeter_sensor faces the positive-strafe side) ----------
    static final double WALL_SLOW_ZONE_IN = 12.0;  // Slow down once the wall is this close.
    static final double WALL_FAST_SPEED = 0.6;
    static final double WALL_SLOW_SPEED = 0.25;

    protected final Hardware robot = new Hardware(this);
    protected final ElapsedTime matchTimer = new ElapsedTime(); // Time since start. Never reset mid-path.
    private final ElapsedTime moveTimer = new ElapsedTime();    // Timeout timer for individual moves.
    private final ElapsedTime ballDebounce = new ElapsedTime();

    private boolean addDelay = false;
    protected String routeNote = "";     // Optional note shown in the final telemetry (e.g. which branch ran).
    protected int ballCount = 0;         // Balls collected since the catapult last emptied the robot.
    private boolean ballPresent = false; // True while a ball is in front of ball_sensor.

    /** The auto's route. Called once after START (and the optional delay). */
    protected abstract void runPath();

    @Override
    public final void runOpMode() {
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

        runPath();

        telemetry.addData("Path", "Complete");
        if (!routeNote.isEmpty()) telemetry.addData("Route", routeNote);
        if (!tagCheckNote.isEmpty()) telemetry.addData("Tag check", tagCheckNote);
        telemetry.addData("Balls collected", "%d / %d", ballCount, MAX_BALLS);
        telemetry.addData("Wall distance (in)", "%.1f", wallDistanceInches());
        telemetry.addData("Match time (s)", "%.1f", matchTimer.seconds());
        telemetry.update();
    }

    /** True if `seconds` more of driving still fits inside the autonomous period. */
    protected boolean hasTimeFor(double seconds) {
        return matchTimer.seconds() + seconds <= AUTO_LENGTH_S;
    }

    // =====================================================================================
    // Driving
    // =====================================================================================

    /** Drive forward (positive) or backward (negative) the same distance on all four wheels. */
    protected void driveStraight(double speed, double inches, double timeoutS) {
        encoderDrive(speed, inches, inches, inches, inches, timeoutS);
    }

    // Move each wheel a given distance using RUN_TO_POSITION.
    // Stops as soon as ANY wheel reaches its target (or on timeout).
    protected void encoderDrive(double speed,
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
        sleep(SETTLE_MS);
    }

    // Strafe sideways: positive = the direction the old strafeLeft() moved, negative = opposite.
    // Waits until ALL wheels reach their targets (or on timeout).
    protected void strafe(double speed, double inches) {
        if (!opModeIsActive()) return;

        int[] t = startStrafe(speed, inches);
        while (opModeIsActive() && moveTimer.seconds() < STRAFE_TIMEOUT_S && anyDriveMotorBusy()) {
            telemetry.addData("Motion", "Strafe %.1f in", inches);
            reportDrivePositions(t[0], t[1], t[2], t[3]);
            telemetry.update();
        }

        stopAndReturnToEncoderMode();
    }

    // Strafe (positive direction) toward the wall, slowing near it, and stop stopInches away.
    // maxInches caps the move in case the sensor never sees the wall.
    protected void strafeToWall(double maxInches, double stopInches) {
        if (!opModeIsActive()) return;

        int[] t = startStrafe(WALL_FAST_SPEED, maxInches);
        double wall = wallDistanceInches();
        while (opModeIsActive() && moveTimer.seconds() < STRAFE_TIMEOUT_S && anyDriveMotorBusy()
                && wall > stopInches) {
            setDrivePower(wall < WALL_SLOW_ZONE_IN ? WALL_SLOW_SPEED : WALL_FAST_SPEED);

            telemetry.addData("Motion", "Strafing to wall");
            telemetry.addData("Wall distance (in)", "%.1f (stop at %.1f)", wall, stopInches);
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

    protected double wallDistanceInches() {
        return robot.perimeter_sensor.getDistance(DistanceUnit.INCH);
    }

    // Turn in place to an absolute heading (degrees from start heading) using the IMU.
    // Proportional control: power = error * P_TURN_GAIN, clipped to TURN_SPEED.
    protected void turnToHeading(double targetHeading) {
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
        sleep(SETTLE_MS);
    }

    /** Positive turn = counter-clockwise (left wheels backward, right wheels forward). */
    private void setTurnPower(double turn) {
        robot.leftFront.setPower(-turn);
        robot.leftBack.setPower(-turn);
        robot.rightFront.setPower(turn);
        robot.rightBack.setPower(turn);
    }

    protected double getHeading() {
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

    // Fire the catapult `shots` times, pausing pauseMs between shots, with the intake feeding at feedPower.
    // Firing empties the robot, so the ball count resets to 0.
    protected void fireCatapult(int shots, long pauseMs, double feedPower) {
        robot.intake1.setPower(feedPower);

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
            sleep(pauseMs);
        }

        robot.catapult.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.catapult.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.intake1.setPower(0);
        ballCount = 0;
        ballPresent = false;
    }

    // Run the intake until MAX_BALLS are counted or time runs out. Does nothing if already full.
    protected void intakeUntilFull(double power, double seconds) {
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
    // Limelight
    // =====================================================================================

    // Frames older than this are ignored. A stale frame can show a tag that has since fallen over,
    // or hide one that is there now.
    static final long LL_MAX_STALENESS_MS = 150;
    // Time for the Limelight to switch pipelines (and settle exposure) before we trust its frames.
    static final long LL_PIPELINE_SWITCH_MS = 300;

    /** Result of looking for an AprilTag. NO_CAMERA = no fresh frames at all, so we learned nothing. */
    public enum TagCheck { SEEN, NOT_SEEN, NO_CAMERA }

    /** What the last checkTag() saw. Shown in the final telemetry so a bad match can be diagnosed. */
    protected String tagCheckNote = "";

    // Start the Limelight on the given pipeline. Call once at the start of runPath().
    protected void startLimelight(int pipeline) {
        robot.limelight.pipelineSwitch(pipeline);
        robot.limelight.start();
    }

    /** True if the frame is recent enough to trust. */
    static boolean isFresh(LLResult result) {
        return result != null && result.getStaleness() <= LL_MAX_STALENESS_MS;
    }

    /** True if the frame is fresh and contains AprilTag tagId. Also used by TipCheckTest. */
    static boolean resultHasTag(LLResult result, int tagId) {
        if (!isFresh(result) || result.getFiducialResults() == null) return false;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (tag.getFiducialId() == tagId) return true;
        }
        return false;
    }

    // Look for tagId on each pipeline in turn (timeoutS each), stopping as soon as it is seen.
    // Pass a second pipeline tuned for dim light (higher exposure/gain) as a backup for bad lighting.
    // Leaves the Limelight on pipelines[0] afterwards.
    protected TagCheck checkTag(int tagId, double timeoutS, int... pipelines) {
        ElapsedTime timer = new ElapsedTime();
        StringBuilder note = new StringBuilder();
        boolean anyFresh = false;
        TagCheck outcome = TagCheck.NOT_SEEN;

        for (int i = 0; i < pipelines.length && opModeIsActive() && outcome != TagCheck.SEEN; i++) {
            if (pipelines.length > 1) {
                robot.limelight.pipelineSwitch(pipelines[i]);
                sleep(LL_PIPELINE_SWITCH_MS);
            }
            int fresh = 0;
            timer.reset();
            while (opModeIsActive() && timer.seconds() < timeoutS) {
                LLResult result = robot.limelight.getLatestResult();
                if (isFresh(result)) fresh++;
                if (resultHasTag(result, tagId)) {
                    outcome = TagCheck.SEEN;
                    break;
                }
                telemetry.addData("Looking for tag", "%d on pipeline %d (%.1f s left)",
                        tagId, pipelines[i], timeoutS - timer.seconds());
                telemetry.update();
                sleep(10);
            }
            if (fresh > 0) anyFresh = true;
            note.append(String.format("P%d %s (%d fresh)  ", pipelines[i],
                    outcome == TagCheck.SEEN ? "SEEN" : "not seen", fresh));
        }

        if (outcome != TagCheck.SEEN && !anyFresh) outcome = TagCheck.NO_CAMERA;
        if (pipelines.length > 1) robot.limelight.pipelineSwitch(pipelines[0]);

        tagCheckNote = "Tag " + tagId + " -> " + outcome + " | " + note.toString().trim();
        return outcome;
    }

    // True as soon as the Limelight sees AprilTag tagId on its current pipeline; false if not seen in timeoutS.
    protected boolean seesTag(int tagId, double timeoutS) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < timeoutS) {
            if (resultHasTag(robot.limelight.getLatestResult(), tagId)) return true;
            telemetry.addData("Looking for tag", "%d (%.1f s left)", tagId, timeoutS - timer.seconds());
            telemetry.update();
        }
        return false;
    }

    // =====================================================================================
    // Drive motor helpers
    // =====================================================================================

    private int inchesToCounts(double inches) {
        return (int) Math.round(inches * COUNTS_PER_INCH);
    }

    protected void setDriveMode(DcMotor.RunMode mode) {
        robot.leftFront.setMode(mode);
        robot.rightFront.setMode(mode);
        robot.leftBack.setMode(mode);
        robot.rightBack.setMode(mode);
    }

    protected void setDrivePower(double power) {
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
