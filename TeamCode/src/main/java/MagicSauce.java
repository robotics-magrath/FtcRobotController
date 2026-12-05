

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.Locale;

@TeleOp(name="BioBuzz Teleop", group="Linear Opmode")
public class  MagicSauce extends LinearOpMode {



    double oldTime = 0;
    private enum RobotState {
        INIT,
        INTAKE,
        WALL_GRAB,
        WALL_UNHOOK,
        HOVER_HIGH,
        CLIP_HIGH,
        LOW_BASKET,
        MANUAL
    }

    private RobotState currentState = RobotState.INIT;

    // --- set positions for disengager ---
    private static final double BLOCKED = -0.4;
    private static final double UNBLOCKED = 1.0;

    private static final double  LIFTED = -1.0;
    private static final double UNLIFTED = 1.0;


    // --- important variables ---
    private int targetIntake = 0;
    private boolean Inactor = false;
    private boolean shooterstop = false;
    private boolean liftUp = false;
    private double shooterOrder = 0;
    private double Reingager = 0;
    private double shootPower = 0;
    private double maxVel = 2000;
    private double F = 32767.0/maxVel;
    private double P = 0.1 * F;
    private double I = 0.1 * P;
    private double D = 0;


   public DcMotorEx Shooter;




    // --- Helper class for timing
    class Robott {
        long startTime;
        long currentTime;
        double xoff;
        double yoff;
        GoBildaPinpointDriver odo;


        void start(GoBildaPinpointDriver startodo) {

            odo = startodo;
             /*
        Set the odometry pod positions relative to the point that the odometry computer tracks around.
        The X pod offset refers to how far sideways from the tracking point the
        X (forward) odometry pod is. Left of the center is a positive number,
        right of center is a negative number. the Y pod offset refers to how far forwards from
        the tracking point the Y (strafe) odometry pod is. forward of center is a positive number,
        backwards is a negative number.
         */
            odo.setOffsets(-84.0, -168.0, DistanceUnit.MM); //these are tuned for 3110-0002-0001 Product Insight #1

        /*
        Set the kind of pods used by your robot. If you're using goBILDA odometry pods, select either
        the goBILDA_SWINGARM_POD, or the goBILDA_4_BAR_POD.
        If you're using another kind of odometry pod, uncomment setEncoderResolution and input the
        number of ticks per unit of your odometry pod.
         */
            odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
            //odo.setEncoderResolution(13.26291192, DistanceUnit.MM);


        /*
        Set the direction that each of the two odometry pods count. The X (forward) pod should
        increase when you move the robot forward. And the Y (strafe) pod should increase when
        you move the robot to the left.
         */
            odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);


        /*
        Before running the robot, recalibrate the IMU. This needs to happen when the robot is stationary
        The IMU will automatically calibrate when first powered on, but recalibrating before running
        the robot is a good idea to ensure that the calibration is "good".
        resetPosAndIMU will reset the position to 0,0,0 and also recalibrate the IMU.
        This is recommended before you run your autonomous, as a bad initial calibration can cause
        an incorrect starting value for x, y, and heading.
         */
            //odo.recalibrateIMU();
            odo.resetPosAndIMU();

            startTime = System.currentTimeMillis();
            currentTime = 0;
        }

        void update() {
            odo.update();
            currentTime = System.currentTimeMillis() - startTime;
        }

        long getTime() {
            return currentTime;
        }

        String getPosition() {
            Pose2D pos = odo.getPosition();
            return String.format(Locale.US, "{X: %.3f, Y: %.3f, H: %.3f}", pos.getX(DistanceUnit.MM), pos.getY(DistanceUnit.MM), pos.getHeading(AngleUnit.DEGREES));

        }

        String getVelocity() {
            return String.format(Locale.US,"{XVel: %.3f, YVel: %.3f, HVel: %.3f}", odo.getVelX(DistanceUnit.MM), odo.getVelY(DistanceUnit.MM), odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));

        }
    }

    @Override
    public void runOpMode() {
        // --- Hardware Mapping ---
        DcMotor Leftbw = hardwareMap.dcMotor.get("Leftbw");
        DcMotor Rightbw = hardwareMap.dcMotor.get("Rightbw");
        DcMotor Rightfw = hardwareMap.dcMotor.get("Rightfw");
        DcMotor Leftfw = hardwareMap.dcMotor.get("Leftfw");
        DcMotor Intake = hardwareMap.dcMotor.get("Intake");

        Servo blocker = hardwareMap.get(Servo.class, "blocker");
        Servo lifter = hardwareMap.get(Servo.class, "lifter");
        Shooter = hardwareMap.get(DcMotorEx.class, "bluey");
        // --- Drive motor setup ---
        Rightfw.setDirection(DcMotorSimple.Direction.REVERSE);
        Rightbw.setDirection(DcMotorSimple.Direction.REVERSE);
        Rightfw.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Rightbw.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Leftfw.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Leftbw.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // --- Intake setup ---
        Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Intake.setPower(targetIntake);

        // --- Shooter setup ---
        Shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Shooter.setVelocityPIDFCoefficients(P, I, D, F);




        // Wait for the game to start (driver presses START)
        waitForStart();
        resetRuntime();
        Robott timer = new Robott();
        timer.start(hardwareMap.get(GoBildaPinpointDriver.class,"odowheels"));
        int wait = 0;
        int bumpWait = 0;

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {


            double newTime = getRuntime();
            double loopTime = newTime-oldTime;
            double frequency = 1/loopTime;
            oldTime = newTime;


            /*
            gets the current Position (x & y in mm, and heading in degrees) of the robot, and prints it.
             */
            telemetry.addData("Position", timer.getPosition());
            telemetry.addData("Velocity", timer.getVelocity());
            telemetry.addData("Status", "Initialized");


        waitForStart();


        if (shooterstop == true) {
            wait += 1;
        }
        if (wait == 30) {
            shooterstop = false;
            wait = 0;
        }
            //--- shooter controls ---


            if (gamepad2.dpad_up && !shooterstop) {
                shootPower = 0.57;
                shooterstop = true;
                blocker.setPosition(UNBLOCKED);
            } else if (gamepad2.dpad_down && !shooterstop){
                shootPower = 0;
                shooterstop = true;
                blocker.setPosition(BLOCKED);
            }

            //--- intake controls ---
            if (gamepad2.dpad_left) {
                targetIntake = 1;
            } else if (gamepad2.dpad_right) {
                targetIntake = 0;
            }
            if (gamepad2.x) {
                targetIntake = -1;
            }


            //--- lifter controls ---
           if (gamepad2.left_bumper) {
               lifter.setPosition(LIFTED);
               liftUp = true;
           }

           if (liftUp == true) {
               bumpWait += 1;
           }

           if (bumpWait == 50) {
               lifter.setPosition(UNLIFTED);
               liftUp = false;
               bumpWait = 0;
           }


            // --- Drive control ---
            double forward = gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;
     
            double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1.25);

            Leftfw.setPower((forward + strafe - turn/1.25) / denominator);
            Leftbw.setPower((forward - strafe - turn/1.25) / denominator);
            Rightfw.setPower((forward + strafe + turn/1.25) / denominator);
            Rightbw.setPower((forward - strafe + turn/1.25) / denominator);

            // --- power settings for intake and shooter ---
                Shooter.setVelocity(shootPower * maxVel);
                Intake.setPower(targetIntake);

            // --- Telemetry ---
            telemetry.addData("lifter postition" ,lifter.getPosition());
            telemetry.addData("turret power" ,shootPower);
            telemetry.addData("shooter velocity" , Shooter.getVelocity());
            telemetry.addData("Reingager" , Reingager);
            telemetry.update();
        }
    }
}
