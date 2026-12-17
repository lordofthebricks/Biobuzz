package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;

import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DigitalChannelImpl;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
//import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;


public class Hardware {

    public DcMotorEx leftFront;
    public DcMotorEx leftBack;
    public DcMotorEx rightBack;
    public DcMotorEx rightFront;
    //public DcMotor kickstand;
    public DcMotor catapult;

    public GoBildaPrismDriver LED;

    public DistanceSensor ballSensor;

    public Limelight3A limelight;

    public DistanceSensor perimeter_sensor;

    //public Servo pollenGate;


   // public RevBlinkinLedDriver blink;
   // public RevBlinkinLedDriver.BlinkinPattern pattern;

    private LinearOpMode myopmode;

    public IMU             imu         = null;      // Control/Expansion Hub IMU

  //  DcMotorEx tilt;
  //  DcMotorEx slide;

 //   CRServo intake1;
    DcMotor intake1;
    //CRServo intake2;
   // CRServo intake3;
    //Servo wrist;
    //TouchSensor limit;
    //DistanceSensor distance1;
    //DistanceSensor distance2;

  //  private static final double SLIDE_PULLY_DIAMETER = 1.504;

 //   private static final double SLIDE_TICKS_PER_REV = 384.5;
   // public static final double TILT_TICKS_PER_REV = 537.7;
    //WHEELS
    public static final double     COUNTS_PER_MOTOR_REV    = 537.7 ;   // eg: GoBILDA 312 RPM Yellow Jacket
    public static final double     DRIVE_GEAR_REDUCTION    = 1.0 ;     // No External Gearing.
    public static final double     WHEEL_DIAMETER_INCHES   = 4.0 ;     // For figuring circumference
    public static final double     COUNTS_PER_INCH         = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_INCHES * 3.1415);

    //CATAPULT

   // public static final double     COUNTS_PER_CATAPULT_MOTOR_REV    = 1425.1 ;   // eg: GoBILDA 117 RPM Yellow Jacket
    public static final double     COUNTS_PER_CATAPULT_MOTOR_REV    = 1992.6 ;   // eg: GoBILDA 84 RPM Yellow Jacket

    public static final double     CATAPULT_GEAR_REDUCTION    = 28.0 ;     // No External Gearing.
    public static final double     CATAPULT_WHEEL_DIAMETER_INCHES   = 1.0 ;     // For figuring circumference
    public static final double     COUNTS_PER_CATAPULT_INCH         = (COUNTS_PER_CATAPULT_MOTOR_REV * CATAPULT_GEAR_REDUCTION) /
            (CATAPULT_WHEEL_DIAMETER_INCHES * 3.1415);

    //   public static final double SLIDE_TICKS_PER_INCH = SLIDE_TICKS_PER_REV/(Math.PI * SLIDE_PULLY_DIAMETER);
 //   public static final double TILT_TICKS_PER_INCH = TILT_TICKS_PER_REV * 0.2/(Math.PI * 1.0);
  //  public static final int MAX_SLIDE_POSITION = (int) (20 * SLIDE_TICKS_PER_INCH);
 public Hardware(LinearOpMode myopmode) {
     this.myopmode = myopmode;
 }

    public int init(HardwareMap hwMap){

        try {

          //  LimitHang = hwMap.get(TouchSensor.class, "LimitHang");
          //  LimitSlide = hwMap.get(TouchSensor.class, "LimitSlide");
            leftFront = hwMap.get(DcMotorEx.class, "leftFront"); //Control Motor Hub 2
            leftBack = hwMap.get(DcMotorEx.class, "leftBack"); //Control Motor Hub 3
            rightBack = hwMap.get(DcMotorEx.class, "rightBack"); //Control Motor Hub 1
            rightFront = hwMap.get(DcMotorEx.class, "rightFront"); //Control Motor Hub 0
            catapult = hwMap.get(DcMotor.class, "catapult"); //Expansion Hub Motor Hub 0
          //  kickstand = hwMap.get(DcMotor.class, "kick"); //Expansion Hub Motor Hub 0
           // ballDistance =  hwMap.get(DistanceSensor.class, "ball_sensor");
            limelight = hwMap.get(Limelight3A.class, "limelight");
           LED = hwMap.get(GoBildaPrismDriver.class, "prism");
           perimeter_sensor = hwMap.get(DistanceSensor.class, "perimeter_sensor");
           ballSensor= hwMap.get(DistanceSensor.class, "ball_sensor");
            //pollenGate = hwMap.get(Servo.class, "pollenGate");

            //  blink =  hwMap.get(RevBlinkinLedDriver.class, "blink");

            /* The next two lines define Hub orientation.
             * The Default Orientation (shown) is when a hub is mounted horizontally with the printed logo pointing UP and the USB port pointing FORWARD.
             *
             * To Do:  EDIT these two lines to match YOUR mounting configuration.
             */
            RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
            RevHubOrientationOnRobot.UsbFacingDirection  usbDirection  = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
            RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);

            imu = hwMap.get(IMU.class, "imu");
            imu.initialize(new IMU.Parameters(orientationOnRobot));

            //  tilt = hwMap.get(DcMotorEx.class, "Tilt");
          //  slide = hwMap.get(DcMotorEx.class, "Slide");
           // wrist = hwMap.get(Servo.class,"Wrist");
            //intake1 = hwMap.get(CRServo.class, "intake"); //Control Hub Servo 0
            intake1 = hwMap.get(DcMotor.class, "intake");
            //intake2 = hwMap.get(CRServo.class, "intake2");
            //intake3 = hwMap.get(CRServo.class, "intake3");


            leftFront.setDirection(DcMotor.Direction.REVERSE);
            leftBack.setDirection(DcMotor.Direction.REVERSE);
            rightFront.setDirection(DcMotor.Direction.FORWARD);
            rightBack.setDirection(DcMotor.Direction.FORWARD);

            catapult.setDirection(DcMotor.Direction.FORWARD);
            //intake1.setDirection(DcMotor.Direction.FORWARD);

            rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            catapult.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            //kickstand.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

            //Rev2mDistanceSensor sensorTimeOfFlight = (Rev2mDistanceSensor) GoalDistance;
           // kickstand.setPower(0);


        } catch (Exception e) {
            try {
                throw e;
            } catch (Exception ex) {
                throw new RuntimeException(ex);
            }

        }

        return 1;
    }

}