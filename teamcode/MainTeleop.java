package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

import static org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;


@TeleOp(name = "Main Teleop", group="COMPETITION")
public class MainTeleop extends LinearOpMode {


    final double MAX_SPEED = 0.8;
    final double STRAFE_SPEED = 0.9;
    final double SLOW_STRAFE_SPEED = 0.4;
    final double STRAFE_THRESHOLD = 0.8;
    final double CATAPULT_ARM_UP_POWER = 1.0;  //Catapult Arm
    // Ball counting
    // Pollen gate servo positions
    final double SERVO_UP = 0.20;
    final double SERVO_DOWN = 0.75;
    int ballCount = 0;

    //final double BALL_DETECT_DISTANCE = 2.0; // Inches
    //final double BALL_CLEAR_DISTANCE = 2.5;  // Inches

    //final long BALL_DEBOUNCE_TIME = 200; // Milliseconds

   // boolean ballInSensor = false;
   // boolean ballCounted = false;

    //long ballDetectionStart = 0;

    Hardware robot =
            new Hardware(this);


    public double distance;
    //public RevBlinkinLedDriver blink;
    //public RevBlinkinLedDriver.BlinkinPattern AlliancePattern = RevBlinkinLedDriver.BlinkinPattern.BLUE;

    //   int slideRestingPos = 0;
//int slideMaxPosition;
//    int slideCurrentPosition;
    //Hardware robot = new Hardware(this);
    //  int normal = 1;

       /* public void init() {
        if (robot.init(hardwareMap) != 1) {
            telemetry.addLine("Issue Initalizing");
            telemetry.update();
            stop();
        }*/

    // robot.slide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    //  robot.slide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    //  slideRestingPos = robot.slide.getCurrentPosition();
    // slideMaxPosition = slideRestingPos - (BombadilHardware.MAX_SLIDE_POSITION);
    //robot.slide.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    //robot.tilt.setTargetPosition(robot.tilt.getCurrentPosition());
    //robot.slide.setTargetPosition(robot.slide.getCurrentPosition());
    //  }



    @Override
    public void runOpMode() {

        Hardware robot = new Hardware(this);
        robot.init(hardwareMap);

        robot.limelight.setPollRateHz(100); // This sets how often we ask Limelight for data (100 times per second)
        robot.limelight.start(); // This tells Limelight to start looking!

        //blink =  hardwareMap.get(RevBlinkinLedDriver.class, "blink");

        //intake1=hardwareMap.get(CRServo.class,"intake");
        //robot.=hardwareMap.get(DcMotor.class,"intake");


        //Rev2mDistanceSensor sensorTimeOfFlight = (Rev2mDistanceSensor) GoalDistance;
        // blink.setPattern(AlliancePattern);

        PrismAnimations.Solid solid = new PrismAnimations.Solid(Color.BLUE);
        PrismAnimations.RainbowSnakes rainbowSnakes = new PrismAnimations.RainbowSnakes();

        telemetry.setMsTransmissionInterval(11);

        telemetry.update();

        robot.limelight.pipelineSwitch(2);

        robot.limelight.start();


        waitForStart();

        while (opModeIsActive()) {

            LLStatus status = robot.limelight.getStatus();
            telemetry.addData("Name", "%s",
                    status.getName());
            telemetry.addData("LL", "Temp: %.1fC, CPU: %.1f%%, FPS: %d",
                    status.getTemp(), status.getCpu(), (int) status.getFps());
            telemetry.addData("Pipeline", "Index: %d, Type: %s",
                    status.getPipelineIndex(), status.getPipelineType());
            telemetry.update();

            LLResult result = robot.limelight.getLatestResult();
            if (result.isValid()) {
                // Access general information
                Pose3D botpose = result.getBotpose();
                double captureLatency = result.getCaptureLatency();
                double targetingLatency = result.getTargetingLatency();
                double parseLatency = result.getParseLatency();
                telemetry.addData("LL Latency", captureLatency + targetingLatency);
                telemetry.addData("Parse Latency", parseLatency);
                telemetry.addData("PythonOutput", java.util.Arrays.toString(result.getPythonOutput()));

                telemetry.addData("tx", result.getTx());
                telemetry.addData("txnc", result.getTxNC());
                telemetry.addData("ty", result.getTy());
                telemetry.addData("tync", result.getTyNC());

                telemetry.addData("Botpose", botpose.toString());

                telemetry.update();
                // Access fiducial results
                List<LLResultTypes.FiducialResult> fiducialResults = result.getFiducialResults();
                for (LLResultTypes.FiducialResult fr : fiducialResults) {
                    telemetry.addData("Fiducial", "ID: %d, Family: %s, X: %.2f, Y: %.2f", fr.getFiducialId(), fr.getFamily(), fr.getTargetXDegrees(), fr.getTargetYDegrees());
                    telemetry.update();
                }
            }
            //distance = robot.ballDistance.getDistance(INCH);
            //telemetry.addData("BALL DISTANCE: ", distance);
            //telemetry.update();

            double lf, lb, rf, rb;

            //tank
            double l = Math.abs(gamepad1.left_stick_y) >= 0.2 ? gamepad1.left_stick_y * MAX_SPEED : 0.0;
            double r = Math.abs(gamepad1.right_stick_y) >= 0.2 ? gamepad1.right_stick_y * MAX_SPEED : 0.0;
            lf = l;
            lb = l;
            rf = r;
            rb = r;

            //stick strafe
            if (gamepad1.left_stick_x <= -STRAFE_THRESHOLD) {
                lf = STRAFE_SPEED;
                lb = -STRAFE_SPEED;
                rf = -STRAFE_SPEED;
                rb = STRAFE_SPEED;
            } else if (gamepad1.right_stick_x >= STRAFE_THRESHOLD) {
                lf = -STRAFE_SPEED;
                lb = STRAFE_SPEED;
                rf = STRAFE_SPEED;
                rb = -STRAFE_SPEED;
            }

            //Dpad forward/back
            if (gamepad1.dpad_up) {
                lf = lb = rf = rb = -SLOW_STRAFE_SPEED;
            } else if (gamepad1.dpad_down) {
                lf = lb = rf = rb = SLOW_STRAFE_SPEED;
            }

            //Dpad Strafe
            if (gamepad1.dpad_right) {
                lf = -SLOW_STRAFE_SPEED;
                lb = SLOW_STRAFE_SPEED;
                rf = SLOW_STRAFE_SPEED;
                rb = -SLOW_STRAFE_SPEED;
            } else if (gamepad1.dpad_left) {
                lf = SLOW_STRAFE_SPEED;
                lb = -SLOW_STRAFE_SPEED;
                rf = -SLOW_STRAFE_SPEED;
                rb = SLOW_STRAFE_SPEED;
            }

            //One write per motor
            robot.leftFront.setPower(-lf);
            robot.leftBack.setPower(-lb);
            robot.rightFront.setPower(-rf);
            robot.rightBack.setPower(-rb);

           /* telemetry.addData("LF", robot.leftFront.getVelocity());
            telemetry.addData("LB", robot.leftBack.getVelocity());
            telemetry.addData("RF",robot.rightFront.getVelocity());
            telemetry.addData("RB", robot.rightBack.getVelocity());
            telemetry.update();  */

            // Use gamepad buttons to move catapult arm up (B) and down (A)
            // CATAPULT AND POLLEN GATE

            if (gamepad1.right_trigger >= 0.9) {

                // Move catapult to launch
                robot.catapult.setPower(CATAPULT_ARM_UP_POWER);


            } else {

                // Stop catapult
                robot.catapult.setPower(0);

            }

            // Read ball sensor
            distance = robot.ballSensor.getDistance(INCH);

            long currentTime = System.currentTimeMillis();

// Intake
            if (gamepad1.left_bumper) {

                // Manual outtake always remains available
                robot.intake1.setPower(-0.6);

            } else if (gamepad1.right_bumper && ballCount < 4) {

                // Run intake
                robot.intake1.setPower(0.8);

            } else {

                // Stop intake when released or when 4 balls are collected
                robot.intake1.setPower(0);

            }

// Telemetry
            telemetry.addData("Ball Distance", "%.2f inches", distance);
            telemetry.addData("Balls Collected", "%d / 4", ballCount);
            telemetry.addData("Intake Full", ballCount >= 4);
            telemetry.update();

            if (gamepad2.a) {

                /* Here we insert and update the animation to the Prism, this by default does not
                 * save it to an Artboard, it just starts the Animation playing. If you have
                 * already inserted an animation at a layer height, you can instead call
                 * .updateAnimationFromIndex(LayerHeight.LAYER_0) to update an animation at a
                 * specific layer height without overwriting it completely.*/

                robot.LED.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, solid);
                robot.LED.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_1, rainbowSnakes);
            }

            if (gamepad2.b) {

                /* Clearing the animation doesn't erase any saved Artboards, but it removes all the
                 * currently displayed animations.*/

                robot.LED.clearAllAnimations();
            }

            if (gamepad2.y) {
                /*
                 * Here we save the animation we are currently displaying to Artboard 0.*/

                robot.LED.saveCurrentAnimationsToArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);

            }


/*

            if (distance<=30 && distance>=13){
                telemetry.addData("GOAL DISTANCE: PERFECT!", distance);
                telemetry.update();
                blink.setPattern(RevBlinkinLedDriver.BlinkinPattern.GREEN);



            } else if (distance > 18) {
                telemetry.addData("GOAL DISTANCE: TOO FAR!!", distance);
                telemetry.update();
                blink.setPattern(AlliancePattern);


            } else {
                telemetry.addData("GOAL DISTANCE: TOO CLOSE!", distance);
                telemetry.update();
               // blink.setPattern(RevBlinkinLedDriver.BlinkinPattern.YELLOW);

            }
*/


       /* if (gamepad1.right_bumper)
        {
            robot.tilt.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.tilt.setPower(0.4);
            robot.tilt.setTargetPosition(robot.tilt.getCurrentPosition());
        } else if (gamepad1.right_trigger == 1) {
            robot.tilt.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            robot.tilt.setPower(-0.4);
            robot.tilt.setTargetPosition(robot.tilt.getCurrentPosition());
        } else {
            robot.tilt.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            robot.tilt.setPower(0.5);
        }
*/

         /*   if (gamepad1.left_bumper) {
                robot.slide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                robot.slide.setPower(0.6);
                robot.slide.setTargetPosition(robot.slide.getCurrentPosition());
            } else if (gamepad1.left_trigger == 1 && robot.slide.getCurrentPosition() > slideMaxPosition) {
        /        robot.slide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                robot.slide.setPower(-0.6);
                robot.slide.setTargetPosition(robot.slide.getCurrentPosition());
            } else {
                if(robot.slide.getTargetPosition() < slideMaxPosition){
                    robot.slide.setTargetPosition(slideMaxPosition);
                }

                robot.slide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.slide.setPower(0);
            }*/
        }

    }
}

    /*public double getDistance(){
        return GoalDistance.getDistance(INCH);
    }*/




