/* Copyright (c) 2022 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.Hardware.COUNTS_PER_CATAPULT_INCH;
import static org.firstinspires.ftc.teamcode.Hardware.COUNTS_PER_INCH;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;


/*
 *  This OpMode illustrates the concept of driving an autonomous path based on Gyro (IMU) heading and encoder counts.
 *  The code is structured as a LinearOpMode
 *
 *  The path to be followed by the robot is built from a series of drive, turn or resetRuntime();pause steps.
 *  Each step on the path is defined by a single function call, and these can be strung together in any order.
 *
 *  The code REQUIRES that you have encoders on the drive motors, otherwise you should use: RobotAutoDriveByTime;
 *
 *  This code uses the Universal IMU interface so it will work with either the BNO055, or BHI260 IMU.
 *  To run as written, the Control/Expansion hub should be mounted horizontally on a flat part of the robot chassis.
 *  The REV Logo should be facing UP, and the USB port should be facing forward.
 *  If this is not the configuration of your REV Control Hub, then the code should be modified to reflect the correct orientation.
 *
 *  This sample requires that the drive Motors have been configured with names : left_drive and right_drive.
 *  It also requires that a positive power command moves both motors forward, and causes the encoders to count UP.
 *  So please verify that both of your motors move the robot forward on the first move.  If not, make the required correction.
 *  See the beginning of runOpMode() to set the FORWARD/REVERSE option for each motor.
 *
 *  This code uses RUN_TO_POSITION mode for driving straight, and RUN_USING_ENCODER mode for turning and holding.
 *  Note: This code implements the requirement of calling setTargetPosition() at least once before switching to RUN_TO_POSITION mode.
 *
 *  Notes:
 *
 *  All angles are referenced to the coordinate-frame that is set whenever resetHeading() is called.
 *  In this sample, the heading is reset when the Start button is touched on the Driver Station.
 *  Note: It would be possible to reset the heading after each move, but this would accumulate steering errors.
 *
 *  The angle of movement/rotation is assumed to be a standardized rotation around the robot Z axis,
 *  which means that a Positive rotation is Counter Clockwise, looking down on the field.
 *  This is consistent with the FTC field coordinate conventions set out in the document:
 *  https://ftc-docs.firstinspires.org/field-coordinate-system
 *
 *  Control Approach.
 *
 *  To reach, or maintain a required heading, this code implements a basic Proportional Controller where:
 *
 *      Steering power = Heading Error * Proportional Gain.
 *
 *      "Heading Error" is calculated by taking the difference between the desired heading and the actual heading,
 *      and then "normalizing" it by converting it to a value in the +/- 180 degree range.
 *
 *      "Proportional Gain" is a constant that YOU choose to set the "strength" of the steering response.
 *
 *  Use Android Studio to Copy this Class, and Paste it into your "TeamCode" folder with a new name.
 *  Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
 */

@Autonomous(name="Auto_Shoot_Leave_2nd_tip_1st_bot", group="COMPETITION")
@Disabled public class Auto1stTip2ndTip1stBot20 extends LinearOpMode {

    /* Declare OpMode members. */
    //private DcMotor         leftDrive   = null;
    //private DcMotor         rightDrive  = null;
    //  private IMU             imu         = null;      // Control/Expansion Hub IMU

    private double headingError = 0;

    // These variable are declared here (as class members) so they can be updated in various methods,
    // but still be displayed by sendTelemetry()
    private double targetHeading = 0;
    private double driveSpeed = 0.8;
    private double turnSpeed = 0;
    private double leftSpeed = 0.6;
    private static final int TARGET_TAG_ID = 31;
    private static final double DETECTION_TIMEOUT =2;
    private double rightSpeed = 0.6;
    private int leftFrontTarget = 0;
    private int rightFrontTarget = 0;
    private int leftBackTarget = 0;
    private int rightBackTarget = 0;
    private double walldistance = 2;  //How far should we be away from the goal to shoot?
    private final int setPause = 250;
    private double distance;

    private ElapsedTime runtime = new ElapsedTime();
    Hardware robot =
            new Hardware(this);


    // Calculate the COUNTS_PER_INCH for your specific drive train.
    // Go to your motor vendor website to determine your motor's COUNTS_PER_MOTOR_REV
    // For external drive gearing, set DRIVE_GEAR_REDUCTION as needed.
    // For example, use a value of 2.0 for a 12-tooth spur gear driving a 24-tooth spur gear.
    // This is gearing DOWN for less speed and more torque.
    // For gearing UP, use a gear ratio less than 1.0. Note this will affect the direction of wheel rotation.
   /* static final double     COUNTS_PER_MOTOR_REV    = 537.7 ;   // eg: GoBILDA 312 RPM Yellow Jacket
    static final double     DRIVE_GEAR_REDUCTION    = 1.0 ;     // No External Gearing.
    static final double     WHEEL_DIAMETER_INCHES   = 4.0 ;     // For figuring circumference
    static final double     COUNTS_PER_INCH         = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) /
                                                      (WHEEL_DIAMETER_INCHES * 3.1415);
*/

    // These constants define the desired driving/control characteristics
    // They can/should be tweaked to suit the specific robot drive train.
    static final double DRIVE_SPEED = 0.6;     // Max driving speed for better distance accuracy.
    static final double TURN_SPEED = 0.2;     // Max turn speed to limit turn rate.
    static final double SLOW_DRIVE_SPEED = 0.3;     // Max driving speed for better distance accuracy.
    static final double HEADING_THRESHOLD = 1.0;    // How close must the heading get to the target before moving to next step.
    // Requiring more accuracy (a smaller number) will often make the turn take longer to get into the final position.
    // Define the Proportional control coefficient (or GAIN) for "heading control".
    // We define one value when Turning (larger errors), and the other is used when Driving straight (smaller errors).
    // Increase these numbers if the heading does not correct strongly enough (eg: a heavy robot or using tracks)
    // Decrease these numbers if the heading does not settle on the correct value (eg: very agile robot with omni wheels)
    static final double P_TURN_GAIN = 0.02;     // Larger is more responsive, but also less stable.
    static final double P_DRIVE_GAIN = 0.03;     // Larger is more responsive, but also less stable.
    static final long DelayTime = 5000;  //Delay autonomous start
    private boolean addDelay = false;

    public Boolean DelayedStart = false;

    private  boolean tag31Detected = false;

    private boolean tipSuccessful = false;

    @Override
    public void runOpMode() {

        //Hardware robot = new Hardware(this);
        robot.init(hardwareMap);
        telemetry.addData("DELAY", "Press 'Y' for a 5-Second delay");
        telemetry.update();

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.a) {   // Example: press A to enable delay
                addDelay = true;
            }
            if (gamepad1.b) {   // Example: press B to disable delay
                addDelay = false;
            }

            telemetry.addData("Delay Selected", addDelay ? "YES (5 sec)" : "NO");
            telemetry.addData("Press A to enable, B to disable", "");
            //telemetry.addData("Current catapult position", robot.catapult.getCurrentPosition());
            telemetry.update();
        }

        robot.limelight.pipelineSwitch(2); // Replace 0 with your AprilTag pipeline index
        robot.limelight.start();

        waitForStart();
        runtime.reset();

        if (addDelay) {
            sleep(DelayTime);   // 5 second delay
        }


        //If driver presses Y on the gamepad, add a 5-second delay to the start; if they press 'X', then reset to NO DELAY
      /*  if (gamepad1.yWasPressed()) {
            DelayedStart = true;

            telemetry.addData("5-SECOND DELAY ACTIVATED", "Press 'Y' for a 5-Second delay");
            telemetry.update();
        } else if (gamepad1.x) {
            DelayedStart = false;
            telemetry.addData("5-SECOND DELAY DEACTIVATED", "Press 'Y' for a 5-Second delay");
            telemetry.update();
        }*/

        while (opModeIsActive()) {
            //Delay autonomous start if Y was pressed
            // if (DelayedStart = true)
            //   sleep(DelayTime);

            // Ensure the robot is stationary.  Reset the encoders and set the motors to BRAKE mode
            robot.leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            robot.leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            robot.rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            robot.rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            robot.catapult.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            //robot.kickstand.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

            // robot.kickstand.setPower(0);


            while (opModeInInit()) {
                telemetry.addData("5-SECOND DELAY ACTIVATED", "Press 'Y' for a 5-Second delay");
                telemetry.update();
            }


            // Set the encoders for closed loop speed control, and reset the heading.
            robot.leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            //robot.catapult.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

            // Step through each leg of the path,
            // Notes:   Reverse movement is obtained by setting a negative distance (not speed)
            //          holdHeading() is used after turns to let the heading stabilize
            //          Add a sleep(2000) after any step to keep the telemetry data visible for review

            //


            //runtime.reset()

            //encoderCatapult(-1, 90, 20);


            //forward to launch
            encoderDrive(0.9, 7, 7, 7, 7, 5);

            //launch
            invokeCatapult(4, setPause); //setPause = the number of ticks to wait until the next fire.



            //turn 180
            encoderDrive(0.9, 48, -48, 48, -48, 4);

            // go to garden
            strafeLeft(0.9, 58);

            //go towards pollen
            encoderDrive(1, 13, 13, 13, 13, 2);

            //intake
            runIntakeForTime(0.9, 1.5);

            encoderDrive(1,-1,-1,-1,-1,2);

            strafeLeft(0.6, 3);

            encoderDrive(0.8,4,4,4,4,2);

            runIntakeForTime(0.8,1);

            //go backwards
            encoderDrive(0.8, -8, -8, -8, -8, 2);

            //align to go to other side
            strafeLeft(1, -12);

            //go backward to other side
            encoderDrive(0.8, -105, -105, -105, -105, 4);

            //align with hive
            strafeLeftUntilTag(1, -36, 35);

            //launch
            invokeCatapult(4, setPause);

            //align with parking zone
            encoderDrive(1, 5, 5, 5, 5, 5);

            //park
            strafeLeft(1, 47);




            //encoderDrive(driveSpeed, 20, 20, 20, 20, 0.0);


            telemetry.addData("Path", "Complete");
            telemetry.update();
            sleep(20000);  // Pause to display last telemetry message.
        }
    }

    private void limelightTelemetry() {

        LLResult result = robot.limelight.getLatestResult();
        if (result == null) {
            telemetry.addData("Limelight", "NO RESULT");
            telemetry.update();
            return;
        }

        telemetry.addData("Result Valid", result.isValid());
        telemetry.update();

        if (result.isValid()) {

            List<LLResultTypes.FiducialResult> tags =
                    result.getFiducialResults();

            telemetry.addData("AprilTags Detected", tags.size());
            telemetry.addData(
                    "TARGET TAG 31",
                    isSpecificTagDetected(robot.limelight, 31)
                            ? "FOUND"
                            : "NOT FOUND");
            telemetry.update()

            ;for (LLResultTypes.FiducialResult tag : tags) {
                telemetry.addData(
                        "AprilTag ID",
                        tag.getFiducialId()
                );
                telemetry.update();
            }

        } else {
            telemetry.addData("AprilTags", "NONE DETECTED");
            telemetry.update();
        }

        telemetry.update();
    }


    /*
     * ====================================================================================================
     * Driving "Helper" functions are below this line.
     * These provide the high and low level methods that handle driving straight and turning.
     * ====================================================================================================
     */

    // **********  HIGH Level driving functions.  ********************


    public void moveRobot(double drive, double turn) {
        driveSpeed = drive;     // save this value as a class member so it can be used by telemetry.
        turnSpeed = turn;      // save this value as a class member so it can be used by telemetry.

        leftSpeed = drive - turn;
        rightSpeed = drive + turn;

        // Scale speeds down if either one exceeds +/- 1.0;
        double max = Math.max(Math.abs(leftSpeed), Math.abs(rightSpeed));
        if (max > 1.0) {
            leftSpeed /= max;
            rightSpeed /= max;
        }


        robot.leftFront.setPower(leftSpeed);
        robot.leftBack.setPower(leftSpeed);
        robot.rightFront.setPower(rightSpeed);
        robot.rightBack.setPower(rightSpeed);
    }

    /*
     *  Display the various control parameters while driving
     *
     * @param straight  Set to true if we are driving straight, and the encoder positions should be included in the telemetry.
     */
    private boolean waitForAprilTag(double timeoutSeconds) {

        ElapsedTime detectionTimer = new ElapsedTime();
        detectionTimer.reset();

        while (opModeIsActive() &&
                detectionTimer.seconds() < timeoutSeconds) {

            LLResult result = robot.limelight.getLatestResult();

            if (result != null && result.isValid()) {

                List<LLResultTypes.FiducialResult> tags =
                        result.getFiducialResults();

                for (LLResultTypes.FiducialResult tag : tags) {

                    int detectedID = tag.getFiducialId();

                    telemetry.addData("Detected Tag", detectedID);

                    if (detectedID == TARGET_TAG_ID) {

                        telemetry.addData("RESULT", "CORRECT TAG FOUND!");
                        telemetry.update();

                        return true;
                    }
                }
            }

            telemetry.addData("AprilTag Status", "Searching...");
            telemetry.addData("Time Remaining",
                    "%.1f seconds",
                    timeoutSeconds - detectionTimer.seconds());

            telemetry.update();

            idle();
        }

        telemetry.addData("AprilTag Status", "TIMEOUT - PARKING");
        telemetry.update();

        return false;
    }

    private void strafeLeft(double speed, double distanceInches) {
        int moveCounts = (int) (distanceInches * robot.COUNTS_PER_INCH);

        // Set target positions for strafing left
        robot.leftFront.setTargetPosition(robot.leftFront.getCurrentPosition() + moveCounts);
        robot.rightFront.setTargetPosition(robot.rightFront.getCurrentPosition() - moveCounts);
        robot.leftBack.setTargetPosition(robot.leftBack.getCurrentPosition() - moveCounts);
        robot.rightBack.setTargetPosition(robot.rightBack.getCurrentPosition() + moveCounts);

        // Set motors to RUN_TO_POSITION
        robot.leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // Start motion
        robot.leftFront.setPower(speed);
        robot.rightFront.setPower(speed);
        robot.leftBack.setPower(speed);
        robot.rightBack.setPower(speed);

        // Wait until all motors reach target
        while (opModeIsActive() &&
                (robot.leftFront.isBusy() || robot.rightFront.isBusy() || robot.leftBack.isBusy() || robot.rightBack.isBusy())) {
            telemetry.addData("Strafing Right", "Running to position");
            telemetry.update();
        }

        // Stop all motion
        robot.leftFront.setPower(0);
        robot.rightFront.setPower(0);
        robot.leftBack.setPower(0);
        robot.rightBack.setPower(0);

        // Set motors back to RUN_USING_ENCODER
        robot.leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }


    // === Strafing Right with Encoders ===
    private void strafeRight(double speed, double distanceInches) {
        int moveCounts = (int) (distanceInches * robot.COUNTS_PER_INCH);

        // Set target positions for strafing right
        robot.leftFront.setTargetPosition(robot.leftFront.getCurrentPosition() + moveCounts);
        robot.rightFront.setTargetPosition(robot.rightFront.getCurrentPosition() - moveCounts);
        robot.leftBack.setTargetPosition(robot.leftBack.getCurrentPosition() - moveCounts);
        robot.rightBack.setTargetPosition(robot.rightBack.getCurrentPosition() + moveCounts);

        // Set motors to RUN_TO_POSITION
        robot.leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // Start motion
        robot.leftFront.setPower(speed);
        robot.rightFront.setPower(speed);
        robot.leftBack.setPower(speed);
        robot.rightBack.setPower(speed);

        // Wait until all motors reach target
        while (opModeIsActive() &&
                (robot.leftFront.isBusy() || robot.rightFront.isBusy() || robot.leftBack.isBusy() || robot.rightBack.isBusy())) {
            telemetry.addData("Strafing Right", "Running to position");
            telemetry.update();
        }

        // Stop all motion
        robot.leftFront.setPower(0);

        robot.rightFront.setPower(0);
        robot.leftBack.setPower(0);
        robot.rightBack.setPower(0);

        // Set motors back to RUN_USING_ENCODER
        robot.leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        robot.rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }


    public void invokeCatapult(int interations, int pause) {
        robot.catapult.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.catapult.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Fire motor 3 times
        for (int i = 0; i < interations; i++) {
            // Set target position (example: 1000 ticks forward)
            robot.catapult.setTargetPosition(1994);
            robot.catapult.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            robot.catapult.setPower(-1.0);


            // Wait until motor reaches target
            while (opModeIsActive() && robot.catapult.isBusy()) {
                telemetry.addData("Motor Position", robot.catapult.getCurrentPosition());
                telemetry.update();
            }

            // Stop motor
            robot.catapult.setPower(0);

            // Pause between firings (e.g., 1 second)
            sleep(pause);

            // Reset encoder for next cycle
            robot.catapult.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            robot.catapult.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

    }

    public void encoderCatapult(double speed,
                                double inchesDistance,
                                double timeoutS) {
        int newCatapultTarget;


        // double targetInches = distance.getDistance(DistanceUnit.INCH) - inchesDistance;
        double targetInches = inchesDistance;
        targetInches = -targetInches;
        // Ensure that the opmode is still active
        if (opModeIsActive()) {


            // Determine new target position, and pass to motor controller
            newCatapultTarget = robot.catapult.getCurrentPosition() + (int) Math.round(targetInches * COUNTS_PER_CATAPULT_INCH);


            robot.catapult.setTargetPosition(newCatapultTarget);

            // Turn On RUN_TO_POSITION
            robot.catapult.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            // reset the timeout time and start motion.
            runtime.reset();
            robot.catapult.setPower(Math.abs(speed));

            // keep looping while we are still active, and there is time left, and both motors are running.
            while (opModeIsActive() &&
                    (runtime.seconds() < timeoutS) &&
                    (robot.catapult.isBusy())) {

                // Display it for the driver.
                //telemetry.addData("Path1", "Running to %7d :%7d", newCatapultTarget);
                //telemetry.addData("Path2", "Running at %7d :%7d", robot.catapult.getCurrentPosition()            //telemetry.update();
            }

            // Stop all motion;
            robot.catapult.setPower(0);


            // Turn off RUN_TO_POSITION
            robot.catapult.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

            //  sleep(250);   // optional pause after each move

        }
    }


    private void sendTelemetry(boolean straight) {

        if (straight) {
            telemetry.addData("Motion", "Drive Straight");
            telemetry.addData("Target Pos L:R", "%7d:%7d", leftFrontTarget, leftBackTarget, rightFrontTarget, rightBackTarget);
            telemetry.addData("Actual Pos L:R", "%7d:%7d", robot.leftFront.getCurrentPosition(), robot.rightBack.getCurrentPosition()
                    , robot.rightFront.getCurrentPosition(), robot.rightBack.getCurrentPosition());
        } else {
            telemetry.addData("Motion", "Turning");
        }

    }

    /**
     * read the Robot heading directly from the IMU (in degrees)
     */

    public void driveBeforeWall() {
        while (opModeIsActive() && robot.perimeter_sensor.getDistance(DistanceUnit.INCH) <= walldistance) {
        moveRobot(-DRIVE_SPEED, 0);

            telemetry.addData("Distance (in)", robot.perimeter_sensor.getDistance(DistanceUnit.INCH));
            telemetry.update();
        }

        moveRobot(0,0);  //Stop moving
        telemetry.addData("Final Distance (in)",  robot.perimeter_sensor.getDistance(DistanceUnit.INCH));
        telemetry.update();
    }




    public void encoderDrive(double speed,
                             double leftFrontInches, double rightFrontInches,
                             double leftBackInches, double rightBackInches,
                             double timeoutS) {
        int newLeftFrontTarget;
        int newRightFrontTarget;
        int newLeftBackTarget;
        int newRightBackTarget;

        // Ensure that the OpMode is still active
        if (opModeIsActive()) {

            // Determine new target position, and pass to motor controller
            newLeftFrontTarget = robot.leftFront.getCurrentPosition() + (int) (leftFrontInches * COUNTS_PER_INCH);
            newRightFrontTarget = robot.rightFront.getCurrentPosition() + (int) (rightFrontInches * COUNTS_PER_INCH);
            newLeftBackTarget = robot.leftBack.getCurrentPosition() + (int) (leftBackInches * COUNTS_PER_INCH);
            newRightBackTarget = robot.rightBack.getCurrentPosition() + (int) (rightBackInches * COUNTS_PER_INCH);

            robot.leftFront.setTargetPosition(newLeftFrontTarget);
            robot.rightFront.setTargetPosition(newRightFrontTarget);
            robot.leftBack.setTargetPosition(newLeftBackTarget);
            robot.rightBack.setTargetPosition(newRightBackTarget);

            // Turn On RUN_TO_POSITION
            robot.leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            robot.rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            robot.leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            robot.rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            // reset the timeout time and start motion.
            runtime.reset();
            robot.leftFront.setPower(Math.abs(speed));
            robot.rightFront.setPower(Math.abs(speed));
            robot.leftBack.setPower(Math.abs(speed));
            robot.rightBack.setPower(Math.abs(speed));

            // keep looping while we are still active, and there is time left, and both motors are running.
            // Note: We use (isBusy() && isBusy()) in the loop test, which means that when EITHER motor hits
            // its target position, the motion will stop.  This is "safer" in the event that the robot will
            // always end the motion as soon as possible.
            // However, if you require that BOTH motors have finished their moves before the robot continues
            // onto the next step, use (isBusy() || isBusy()) in the loop test.
            while (opModeIsActive() &&
                    (runtime.seconds() < timeoutS) &&
                    (robot.leftFront.isBusy() && robot.rightFront.isBusy() &&
                            robot.leftBack.isBusy() && robot.rightBack.isBusy())) {

                // Display it for the driver.
                telemetry.addData("Running to", " %7d :%7d", newLeftFrontTarget, newRightFrontTarget, newLeftBackTarget, newRightBackTarget);
                telemetry.addData("Currently at", " at %7d :%7d",
                        robot.leftFront.getCurrentPosition(), robot.rightFront.getCurrentPosition(),
                        robot.leftBack.getCurrentPosition(), robot.rightBack.getCurrentPosition());
                telemetry.update();
            }

            // Stop all motion;
            robot.leftFront.setPower(0);
            robot.rightFront.setPower(0);
            robot.leftBack.setPower(0);
            robot.rightBack.setPower(0);

            // Turn off RUN_TO_POSITION
            robot.leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

            sleep(250);   // optional pause after each move.
        }
    }

    public void runIntakeForTime(double power, double seconds) {
        ElapsedTime intakeTimer = new ElapsedTime();

        // Start the intake (positive = in, negative = out)
        robot.intake1.setPower(power);

        intakeTimer.reset();

        // Wait until the time is up while keeping the OpMode responsive

        while (opModeIsActive() && intakeTimer.seconds() < seconds){
            robot.intake1.setPower(power);
        }

        // Stop the intake
        robot.intake1.setPower(0);
    }

    private boolean isSpecificTagDetected(Limelight3A limelight, int targetTagId) {
        LLResult result = limelight.getLatestResult();

        // Ensure the result is valid before reading fiducials
        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                if (fiducial.getFiducialId() == targetTagId) {
                    return true;
                }
            }
        }
        return false;
    }

   public void strafeLeftUntilTag(double speed, double distanceInches, int targetTagId) {
        int moveCounts = (int) (distanceInches * robot.COUNTS_PER_INCH);

        // Use the same wheel directions and encoder targets as strafeLeft().
        robot.leftFront.setTargetPosition(robot.leftFront.getCurrentPosition() + moveCounts);
        robot.rightFront.setTargetPosition(robot.rightFront.getCurrentPosition() - moveCounts);
        robot.leftBack.setTargetPosition(robot.leftBack.getCurrentPosition() - moveCounts);
        robot.rightBack.setTargetPosition(robot.rightBack.getCurrentPosition() + moveCounts);

        robot.leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        robot.leftFront.setPower(speed);
        robot.rightFront.setPower(speed);
        robot.leftBack.setPower(speed);
        robot.rightBack.setPower(speed);

        boolean tagFound = false;

        // Keep strafing while the encoder target is still being approached.
        // Break immediately when the requested AprilTag appears in the Limelight result.
        while (opModeIsActive() &&
                (robot.leftFront.isBusy() || robot.rightFront.isBusy() ||
                        robot.leftBack.isBusy() || robot.rightBack.isBusy())) {

            if (isSpecificTagDetected(robot.limelight, targetTagId)) {
                tagFound = true;
                break;
            }
        }

}

    public void driveUntilTagOrTarget(int targetTicks, double speed, int targetTagId) {
        // 1. Reset and set target positions for all 4 mecanum motors
        robot.leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.leftBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.rightBack.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        robot.leftFront.setTargetPosition(targetTicks);
        robot.rightFront.setTargetPosition(targetTicks);
        robot.leftBack.setTargetPosition(targetTicks);
        robot.rightBack.setTargetPosition(targetTicks);

        robot.leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.leftBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.rightBack.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // 2. Start driving
        robot.leftFront.setPower(speed);
        robot.rightFront.setPower(speed);
        robot.leftBack.setPower(speed);
        robot.rightBack.setPower(speed);

        // 3. Wait until encoders finish OR the specific AprilTag is detected
        while (opModeIsActive() &&
                robot.leftFront.isBusy() && robot.rightFront.isBusy() &&
                robot.leftBack.isBusy() && robot.rightBack.isBusy()) {

            if (isSpecificTagDetected(robot.limelight, targetTagId)) {
                telemetry.addData("Status", "Tag " + targetTagId + " found! Stopping to launch.");
                telemetry.update();
                break; // Exit the driving loop early
            }
        }
    }
}