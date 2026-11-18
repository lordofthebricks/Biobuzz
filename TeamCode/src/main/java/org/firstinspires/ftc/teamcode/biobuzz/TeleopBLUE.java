package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH;

import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DistanceSensor;


@TeleOp(name = "Teleeop Test 2", group="TEST")
public class TeleopBLUE extends LinearOpMode {

    final double MAX_SPEED = 0.8;
    final double STRAFE_SPEED = 0.9;
    final double SLOW_STRAFE_SPEED = 0.4;
    final double STRAFE_THRESHOLD = 0.8;
    final double CATAPULT_ARM_UP_POWER = 1.0;  //Catapult Arm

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

        //blink =  hardwareMap.get(RevBlinkinLedDriver.class, "blink");

        //intake1=hardwareMap.get(CRServo.class,"intake");
        //robot.=hardwareMap.get(DcMotor.class,"intake");


        //Rev2mDistanceSensor sensorTimeOfFlight = (Rev2mDistanceSensor) GoalDistance;
       // blink.setPattern(AlliancePattern);


        waitForStart();

        while (opModeIsActive()) {

            //distance = robot.ballDistance.getDistance(INCH);
           //telemetry.addData("BALL DISTANCE: ", distance);
           //telemetry.update();

          double lf, lb, rf, rb;

          //tank
            double l = Math.abs(gamepad1.left_stick_y) >= 0.2 ? gamepad1.left_stick_y * MAX_SPEED : 0.0;
            double r = Math.abs(gamepad1.right_stick_y) >= 0.2 ? gamepad1.right_stick_y * MAX_SPEED : 0.0;
            lf = l; lb = l; rf = r; rb = r;

            //stick strafe
            if (gamepad1.left_stick_x <= -STRAFE_THRESHOLD) {
                lf = STRAFE_SPEED; lb = -STRAFE_SPEED; rf = -STRAFE_SPEED; rb = STRAFE_SPEED;
            } else if (gamepad1.right_stick_x >= STRAFE_THRESHOLD) {
                lf = -STRAFE_SPEED; lb = STRAFE_SPEED; rf = STRAFE_SPEED; rb = -STRAFE_SPEED;
            }

            //Dpad forward/back
            if (gamepad1.dpad_up) {
                lf = lb = rf = rb = -SLOW_STRAFE_SPEED;
            } else if (gamepad1.dpad_down) {
                lf = lb = rf = rb = SLOW_STRAFE_SPEED;
            }

            //Dpad Strafe
            if (gamepad1.dpad_right) {
                lf = -SLOW_STRAFE_SPEED; lb = SLOW_STRAFE_SPEED; rf = SLOW_STRAFE_SPEED; rb = -SLOW_STRAFE_SPEED;
            } else if (gamepad1.dpad_left) {
                lf = SLOW_STRAFE_SPEED; lb = -SLOW_STRAFE_SPEED; rf = -SLOW_STRAFE_SPEED; rb = SLOW_STRAFE_SPEED;
            }

            //One write per motor
            robot.leftFront.setPower(-lf);
            robot.leftBack.setPower(-lb);
            robot.rightFront.setPower(-rf);
            robot.rightBack.setPower(-rb);

            telemetry.addData("LF", robot.leftFront.getVelocity());
            telemetry.addData("LB", robot.leftBack.getVelocity());
            telemetry.addData("RF",robot.rightFront.getVelocity());
            telemetry.addData("RB", robot.rightBack.getVelocity());
            telemetry.update();

            // Use gamepad buttons to move catapult arm up (B) and down (A)
            if (gamepad1.right_trigger>= 0.9)
            {
                robot.catapult.setPower(-CATAPULT_ARM_UP_POWER);
            } else {
                robot.catapult.setPower(0.0);
            }

            //Intake
            if (gamepad1.right_bumper) {
                robot.intake1.setPower(0.8);
                distance = robot.ballDistance.getDistance(INCH);
                telemetry.addData("BALL DISTANCE: ", distance);
                telemetry.update();
            } else if (gamepad1.left_bumper) {            //Outtake
                robot.intake1.setPower(-0.6);
            } else {
                robot.intake1.setPower(0);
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

    /*public double getDistance(){
        return GoalDistance.getDistance(INCH);
    }*/
}



