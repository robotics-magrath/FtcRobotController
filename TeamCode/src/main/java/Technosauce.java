import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.internal.system.Deadline;

import java.util.Locale;
import java.util.concurrent.TimeUnit;

@TeleOp(name="BioBuzz Auto", group="Linear Opmode")
public class Technosauce extends LinearOpMode {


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

    private final RobotState currentState = RobotState.INIT;

    // Arm and wrist target positions for each state


    private static final double BLOCKED = -0.4;
    private static final double UNBLOCKED = 1.0;


    private HuskyLens huskyLens;
    private int targetIntake = 0;
    private final int READ_PERIOD = 1;
    private boolean Inactor = false;

    private double Reingager = 0;
    boolean shooterstop = false;
    private double shootPower = 0;
    private double maxVel = 2000;
    private double F = 32767.0/maxVel;
    private double P = 0.1 * F;
    private double I = 0.1 * P;
    private double D = 0;


    public DcMotorEx Shooter;


    // --- Helper class for timing
    static class Robott {


        private static final double  LIFTED = -1.0;
        private static final double UNLIFTED = 1.0;
        public double autoForward = 0;
        public double autoTurn = 0;
        public double autoStrafe = 0;
        public int autoOutput = 0;
        public int autoInput = 0;
        public boolean autoFlick = false;
        private int autoShoot = 0;
        private double Xcord = 0;
        private double Ycord = 0;
        double Dps = 0;
        private double point = 0;
        private int Order = 0;
        private boolean shootState = false;
        private double shooterOrder = 0;
        private int autoLift = 0;
        private double North = Math.PI/2;
        private double South = -Math.PI/2;
        private double East = Math.PI;
        private double West = 0;
        private double autoSpeed = 0;

        // moving variables


        int instruction = 0;
        long startTime;
        long currentTime;

        long targetTime;
        double targetxoff;
        double targetyoff;
        GoBildaPinpointDriver odo;


        void start(GoBildaPinpointDriver startodo) {

            odo = startodo;
             /*
        Set the odometry pod positions relative to the point that
         the odometry computer tracks around.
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
            switch (Order) {
                case 0:
                   Shooting();
                    break;
                case 1:
                    yMove(-30);
                    break;
                case 2:
                    xMove(130);
                    break;
                case 3:
                    yMove(-50);
                    break;
                case 4:

                    break;
                case 5:

                    break;
                case 6:

                    break;


            }
        }

        long getTime() {
            return currentTime;
        }


        String getPositionString() {
            Pose2D pos = odo.getPosition();
            return String.format(Locale.US, "{X: %.3f, Y: %.3f, H: %.3f}", pos.getX(DistanceUnit.CM), pos.getY(DistanceUnit.CM), pos.getHeading(AngleUnit.RADIANS));

        }

        String getVelocityString() {
            return String.format(Locale.US, "{XVel: %.3f, YVel: %.3f, HVel: %.3f}", odo.getVelX(DistanceUnit.MM), odo.getVelY(DistanceUnit.MM), odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));

        }

        Double getXcoord() {
            Pose2D pos = odo.getPosition();
            return pos.getX(DistanceUnit.CM);
        }

        Double getYcoord() {
            Pose2D pos = odo.getPosition();
            return pos.getY(DistanceUnit.CM);
        }

        Double getDcoord() {
            Pose2D pos = odo.getPosition();
            return pos.getHeading(AngleUnit.RADIANS);
        }
        void turn(double Dps) {
            double Ddif = (Dps - getDcoord());
            double Dspeed = (Ddif / 2);
            if (Ddif >= 0.3) {
                this.autoTurn = Dspeed;
            } else if (Ddif <= -0.3) {
                this.autoTurn = -Dspeed;
            } else if (Ddif <= 0.3 && Ddif >= -0.3) {
                this.autoTurn = 0;
            }
        }

        void Shooting() {
            shooterOrder += 1;

            if (!shootState)
                if (shooterOrder >= 0 && shooterOrder <= 150){
                this.autoLift = (int) UNLIFTED;
                this.autoInput = 1;
                this.autoShoot = 1;
                }  else if (shooterOrder >= 150) {
                this.autoInput = 0;
                this.autoShoot = 0;
                shootState = true;
                }
            if (shootState == true) {
                shooterOrder = 0;
                Order += 1;
            }
        }

        void xMove(double Xps) {
            double Xdif = (Xps - getXcoord());
            if (Xdif >= 4) {
                this.autoForward = this.autoSpeed;
            } else if (Xdif <= 0) {
                this.autoForward = -this.autoSpeed;
            } else if (Xdif >= 0 && Xdif <= 4) {
                this.autoForward = 0;
                Order += 1;
            }
        }

        void yMove (double Yps) {
            double Ydif = (Yps - getYcoord());
            if (Ydif >= 4) {
                this.autoStrafe = this.autoSpeed;
            } else if (Ydif <= 0) {
                this.autoStrafe = -this.autoSpeed;
            } else if (Ydif >= 0 && Ydif <= 4) {
                this.autoStrafe = 0;
                Order += 1;
            }
        }

//        void deceleration(){
//            double Distance = (Math.sqrt((Math.pow((Xdif), 2)) + (Math.pow((Ydif), 2))));
//            double Xdif = (Xps - getXcoord());
//            double Ydif = (Yps - getYcoord());
//
//            if (Distance>=20){
//                this.autoSpeed;
//            } else if (Distance<=20){
//                this.autoSpeed = 0.5;
//            } else if (Distance<=10){
//                this.autoSpeed = 0.25;
//            } else if (Distance == 0){
//                this.autoSpeed = 0;
//            }
//        }



        void MovetoPosition(double Xps, double Yps) {
            double Xdif = (Xps - getXcoord());
            double Ydif = (Yps - getYcoord());
            double Ddif = (Dps - getDcoord());
            double Distance = (Math.sqrt((Math.pow((Xdif), 2)) + (Math.pow((Ydif), 2))));
            double Dswipswap;
            double Speed = (Distance / 10);
            double Dspeed = (Ddif / 2);




            if (Ddif < -0.02) {
                this.autoTurn = Dspeed;
                point = 0;
            } else if (Ddif > 0.02) {
                this.autoTurn = -Dspeed;
            } else if (Ddif <= 0.3 && Ddif >= -0.3) {
                this.autoTurn = 0;
                if (Distance >= 20) {
                    this.autoForward = Speed / 2;
                } else if (Distance <= -20) {
                    this.autoForward = -Speed / 2;
                } else {
                    this.autoForward = 0;
                }
            }
            if (Xcord == Xps && Ycord == Yps) {
                Order += 1;
            }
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
        Shooter = hardwareMap.get(DcMotorEx.class, "bluey");
        Servo lifter = hardwareMap.get(Servo.class, "lifter");
        Servo blocker = hardwareMap.get(Servo.class, "blocker");
        // Husky Hardware Mapping
        huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");

        // --- Drive motor setup ---
        Rightfw.setDirection(DcMotorSimple.Direction.REVERSE);
        Rightbw.setDirection(DcMotorSimple.Direction.REVERSE);
        Deadline rateLimit = new Deadline(READ_PERIOD, TimeUnit.SECONDS);

        // --- Intake setup ---
        Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        // --- Shooter setup ---
        Shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Shooter.setVelocityPIDFCoefficients(P, I, D, F);





        // Wait for the game to start (driver presses START)
        waitForStart();
        resetRuntime();
        Robott Bart = new Robott();
        Bart.start(hardwareMap.get(GoBildaPinpointDriver.class, "odowheels"));


        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {


            double newTime = getRuntime();
            double loopTime = newTime-oldTime;
            double frequency = 1 / loopTime;
            double loaded = 1;
            double Autocenter = 0;
            oldTime = newTime;
            //Huskylens
            if (loaded == 1) {
                huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
                HuskyLens.Block[] blocks = huskyLens.blocks();

                if (blocks.length > 0) {
                    // Grab the first detected tag
                    int tagId = blocks[0].id;
                    int xCenter = blocks[0].x;
                    int width = blocks[0].width;
                    int yCenter = blocks[0].y;

                    telemetry.addData("Tag ID", tagId);
                    telemetry.addData("X Position", xCenter);
                    telemetry.addData("Y Position", yCenter);
                    telemetry.addData("Width of Tag", width);

                    if (tagId == 1) {
                        Autocenter = 1;
                    } else if (tagId == 2) {
                        Autocenter = 1;
                    } else if (tagId == 3) {
                        Autocenter = 1;
                    } else if (tagId == 4) {
                        Autocenter = 1;
                    } else if (tagId == 5) {
                        Autocenter = 1;
                    } else if (tagId == 6) {
                        Autocenter = 1;
                    } else if (tagId == 7) {
                        Autocenter = 1;
                    } else if (tagId == 8) {
                        Autocenter = 1;
                    } else if (tagId == 9) {
                        Autocenter = 1;
                    } else if (tagId == 10) {
                        Autocenter = 1;
                    } else if (tagId == 11) {
                        Autocenter = 1;
                    } else if (tagId == 12) {
                        Autocenter = 1;
                    } else if (tagId == 13) {
                        Autocenter = 1;
                    } else if (tagId == 14) {
                        Autocenter = 1;
                    } else if (tagId == 15) {
                        Autocenter = 1;
                    } else if (tagId == 16) {
                        Autocenter = 1;
                    } else {
                        Autocenter = 0;
                    }
                    if (Autocenter == 1) {
                        if (xCenter > 240) {
                            Bart.autoTurn = -0.2;
                        } else if (xCenter < 80) {
                            Bart.autoTurn = 0.2;
                        } else {
                            Bart.autoTurn = 0;
                        }
                        if (yCenter > 200) {
                            Bart.autoForward = -0.2;
                        } else if (yCenter < 40) {
                            Bart.autoForward = 0.2;
                        } else {
                            Bart.autoForward = 0;
                        }
                    }
                    if (Autocenter == 2) {
                        if (xCenter > 240) {
                            Bart.autoTurn = -0.1;
                        } else if (xCenter < 80) {
                            Bart.autoTurn = 0.1;
                        } else {
                            Bart.autoTurn = 0;
                        }
                        if (yCenter > 100) {
                            Bart.autoForward = -0.1;
                        } else if (yCenter < 60) {
                            Bart.autoForward = 0.1;
                        } else {
                           Bart.autoForward = 0;
                        }
                    }
                    if (Autocenter == 3) {
                        if (xCenter > 240) {
                           Bart.autoTurn = -0.1;
                        } else if (xCenter < 80) {
                           Bart.autoTurn = 0.1;
                        } else {
                           Bart.autoTurn = 0;
                        }
                        if (yCenter > 100) {
                           Bart.autoForward = 0.1;
                        } else if (yCenter < 60) {
                           Bart.autoForward = -0.1;
                        } else {
                           Bart.autoForward = 0;
                        }
                    }
                    if (Autocenter == 4) {
                        if (xCenter > 300) {
                           Bart.autoTurn = -0.1;
                        } else if (xCenter < 160) {
                           Bart.autoTurn = 0.1;
                        } else {
                           Bart.autoTurn = 0;
                        }
                        if (yCenter > 100) {
                           Bart.autoForward = -0.1;
                        } else if (yCenter < 60) {
                           Bart.autoForward = 0.1;
                        } else {
                           Bart.autoForward = 0;
                        }
                    }
                }
            } else if (loaded == 0) {
                huskyLens.selectAlgorithm(HuskyLens.Algorithm.OBJECT_RECOGNITION);
            }

            /*
            gets the current Position (x & y in mm, and heading in degrees) of the robot, and prints it.
             */


            telemetry.addData("Velocity",Bart.getVelocityString());
            telemetry.addData("Position",Bart.getPositionString());
            telemetry.addData("Status", "Initialized");
            telemetry.addData("orientation" , Bart.getDcoord());
            telemetry.update();


           Bart.update();

            if (Bart.autoShoot == 1) {
                shootPower = 0.6;
                blocker.setPosition(UNBLOCKED);
            } else if (Bart.autoShoot == 0) {
                shootPower = 0;
                blocker.setPosition(BLOCKED);
            }




                //allows a wait before you can press the button again


               Bart.update();

                // --- Manual arm control with d-pad ---
                Shooter.setVelocity(shootPower * maxVel);
                Intake.setPower(Bart.autoInput);
                lifter.setPosition(Bart.autoLift);


                // --- Drive control ---
                double forward =Bart.autoForward;
                double strafe =Bart.autoStrafe;
                double turn =Bart.autoTurn;
                boolean flick =Bart.autoFlick;

                double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1);

                Leftfw.setPower((forward + strafe + turn) / denominator);
                Leftbw.setPower((forward - strafe + turn) / denominator);
                Rightfw.setPower((forward - strafe - turn) / denominator);
                Rightbw.setPower((forward + strafe - turn) / denominator);


            }
        }
    }
