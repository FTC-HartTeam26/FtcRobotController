package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class Main2627 extends LinearOpMode {
    //creating the motors and servos
    //Drive motors
    private DcMotorEx back_left;
    private DcMotorEx front_left;
    private DcMotorEx front_right;
    private DcMotorEx back_right;
    private DcMotorEx shooter_pollen;
    private CRServo indexer;
    //intake
    private DcMotor intake;
    private Servo flower;
    //inside
    private DcMotor hopper;
    private Servo gate;
    //creating the variables
    boolean flower_ready;
    boolean gate_open;
    int aprilTagNumber;
    String team;
    double speed;

    //stops the code if there are any errors
    @Override
    //runs when you press INIT
    public void runOpMode() {
        //connects the motors nd servos in code to the robot
        back_right = hardwareMap.get(DcMotorEx.class, "back_right");
        front_right = hardwareMap.get(DcMotorEx.class, "front_right");
        front_left = hardwareMap.get(DcMotorEx.class, "front_left");
        back_left = hardwareMap.get(DcMotorEx.class, "back_left");
        shooter_pollen = hardwareMap.get(DcMotorEx.class, "shooter_pollen");
        indexer = hardwareMap.get(CRServo.class, "indexer");
        intake = hardwareMap.get(DcMotor.class, "intake");
        flower = hardwareMap.get(Servo.class, "flower");
        hopper = hardwareMap.get(DcMotor.class, "hopper");
        gate = hardwareMap.get(Servo.class, "gate");

        back_right.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        front_right.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        front_left.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        back_left.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter_pollen.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        back_left.setDirection(DcMotor.Direction.REVERSE);
        front_left.setDirection(DcMotor.Direction.REVERSE);
        hopper.setDirection(DcMotor.Direction.REVERSE);
        shooter_pollen.setDirection(DcMotor.Direction.REVERSE);
        indexer.setDirection(CRServo.Direction.REVERSE);

        //sets the name of the limelight and connects it to the limelight name in the configuration
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");

        flower_ready = false;
        gate_open = false;
        aprilTagNumber = 0;
        team = "red";
        speed = 2000;

        //sets/switchs the current limelight pipeline
        limelight.pipelineSwitch(0);
        limelight.start();

        //waits until play is pressed
        waitForStart();
        //loops code while opmode is running
        while (opModeIsActive()){

            LLResult result = limelight.getLatestResult();

            front_right.setVelocity((gamepad1.left_stick_y * -speed - gamepad1.left_stick_x * speed) - gamepad1.right_stick_x * speed);
            back_right.setVelocity((gamepad1.left_stick_y * -speed + gamepad1.left_stick_x * speed) - gamepad1.right_stick_x * speed);
            front_left.setVelocity((gamepad1.left_stick_y * -speed - gamepad1.left_stick_x * speed) + gamepad1.right_stick_x * speed);
            back_left.setVelocity((gamepad1.left_stick_y * -speed + gamepad1.left_stick_x * speed) + gamepad1.right_stick_x * speed);
            indexer.setPower(1);
            //changing to the team you are on
            if (gamepad1.dpadRightWasPressed()){
                if ("red".equals(team)){
                    team = "blue";
                    aprilTagNumber = 2;
                    limelight.pipelineSwitch(2);
                }else{
                    team = "red";
                    aprilTagNumber = 0;
                    limelight.pipelineSwitch(0);
                }
            }

            if (gamepad1.dpadUpWasPressed()){
                //switching through red team Apriltags
                if ("red".equals(team)) {
                    if (aprilTagNumber == 0) {
                        limelight.pipelineSwitch(1);
                        aprilTagNumber = 1;
                    } else {
                        limelight.pipelineSwitch(0);
                        aprilTagNumber = 0;
                    }
                    //switching through blue team Apriltags
                }else {
                    if (aprilTagNumber == 2) {
                        limelight.pipelineSwitch(3);
                        aprilTagNumber = 3;
                    }else{
                        limelight.pipelineSwitch(2);
                        aprilTagNumber = 2;
                    }
                }
            }

            if (gamepad1.b && result.isValid()) {
                if (result.getTx() < 0) {
                    back_right.setPower(Math.abs(result.getTx()) * (0.75 / 24));
                    front_right.setPower(Math.abs(result.getTx()) * (0.75 / 24));
                    back_left.setPower(Math.abs(result.getTx()) * (-0.75 / 24));
                    front_left.setPower(Math.abs(result.getTx()) * (-0.75 / 24));
                } else {
                    back_right.setPower(Math.abs(result.getTx()) * (-0.75 / 24));
                    front_right.setPower(Math.abs(result.getTx()) * (-0.75 / 24));
                    back_left.setPower(Math.abs(result.getTx()) * (0.75 / 24));
                    front_left.setPower(Math.abs(result.getTx()) * (0.75 / 24));
                }
            }

            if (gamepad1.a){
                //intake and shooting with gate opening
                intake.setPower(1);
                hopper.setPower(.5);
                shooter_pollen.setVelocity(1700);
                gate.setPosition(1);
                gate_open = true;
            }else if (gamepad1.right_trigger > .5){
                //just intake
                hopper.setPower(0);
                shooter_pollen.setVelocity(0);
                intake.setPower(1);
                gate.setPosition(0);
                gate_open = false;
            }else if (gamepad1.right_bumper){
                //just intake in reverse
                hopper.setPower(0);
                shooter_pollen.setVelocity(0);
                intake.setPower(-1);
                gate.setPosition(0);
                gate_open = false;
            }else{
                hopper.setPower(0);
                shooter_pollen.setVelocity(0);
                intake.setPower(0);
                gate.setPosition(0);
                gate_open = false;
            }

            if (gamepad1.xWasPressed()){
                if (!flower_ready){
                    flower.setPosition(.5);
                    flower_ready = true;
                }else{
                    flower.setPosition(0);
                    flower_ready = false;
                }
            }

            /* if (gamepad1.yWasPressed()){
                if (!gate_open){
                    gate.setPosition(1);
                    gate_open = true;
                }else{
                    gate.setPosition(0);
                    gate_open = false;
                }
            } */

            telemetry.addData("Team", team);
            telemetry.addData("AprilTag Found!", result.isValid());
            telemetry.addData("AprilTag Set", aprilTagNumber);
            telemetry.addData("AprilTag X", result.getTx());
            telemetry.addData("AprilTag Y", result.getTy());
            telemetry.addData("AprilTag Area", result.getTa());

            if (aprilTagNumber == 0){
                telemetry.addData("Target Cell", "Red_S");
            }
            if (aprilTagNumber == 1){
                telemetry.addData("Target Cell", "Red_A");
            }
            if (aprilTagNumber == 2){
                telemetry.addData("Target Cell", "Blue_S");
            }
            if (aprilTagNumber == 3){
                telemetry.addData("Target Cell", "Blue_A");
            }

            telemetry.addLine();

            telemetry.addData("back right power", back_right.getPower());
            telemetry.addData("front right power", front_right.getPower());
            telemetry.addData("back left power", back_left.getPower());
            telemetry.addData("front left power", front_left.getPower());
            telemetry.addData("intake power", intake.getPower());
            telemetry.addData("hopper power", hopper.getPower());
            telemetry.addData("flower intake postion", flower.getPosition());

            if (flower_ready){
                telemetry.addLine("READY to intake from flower");
            }else{
                telemetry.addLine("NOT ready to intake from flower");
            }

            if (gate_open){
                telemetry.addLine("Gate is OPEN");
            }else{
                telemetry.addLine("Gate is CLOSED");
            }

            telemetry.update();
        }
    }
}