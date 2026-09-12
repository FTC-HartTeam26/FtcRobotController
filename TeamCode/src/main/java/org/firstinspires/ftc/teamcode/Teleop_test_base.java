package org.firstinspires.ftc.teamcode;

import android.graphics.Color;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name="Teleop_test_base", group="TeleOpModes")
public class Teleop_test_base extends LinearOpMode {
    //Declare class-level objects and variables

    private DcMotor back_left;
    private DcMotor front_left;
    private DcMotor front_right;
    private DcMotor back_right;

    //This is the main method. It runs when you press INIT on the Driver Hub
    //This method also contains the main loop
    @Override
    public void runOpMode() {
        // configure robot
        back_right = hardwareMap.get(DcMotor.class, "back_right");
        front_right = hardwareMap.get(DcMotor.class, "front_right");
        front_left = hardwareMap.get(DcMotor.class, "front_left");
        back_left = hardwareMap.get(DcMotor.class, "back_left");
        //configureDriveMotors();
        //set up drive motor directions
        back_right.setDirection(DcMotor.Direction.REVERSE);
        front_right.setDirection(DcMotor.Direction.REVERSE);
        // confgure limelight section.
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight"); // it tells the control hub the name of your limelight.

        limelight.pipelineSwitch(0); // switches limelight pipeline. (this pipeline  dictates what apriltag it reads)
        limelight.start(); // starts the camera.


        // Wait for the game to start (driver presses START)
        telemetry.addData("Init:", "Press Start");
        telemetry.update();
        waitForStart();

        // Main loop
        // this is what runs after you press Start, doesn't stop looping until you press Stop
        while (opModeIsActive()) {
            //limit motors to half speed
            double drive = gamepad1.left_stick_y * 0.7;
            double strafe = gamepad1.left_stick_x * 0.5;
            double turn = gamepad1.right_stick_x * 0.5;

            //configuration for mecanum wheels is the sum of all inputs (see mecanum diagram)
            double fr = drive + strafe + turn;
            double br = drive - strafe + turn;
            double fl = drive - strafe - turn;
            double bl = drive + strafe - turn;

            //max is used to normalize motor power to a max of 1.0
            double max = Math.max(1.0, Math.max(
                    Math.max(Math.abs(fr), Math.abs(br)),
                    Math.max(Math.abs(fl), Math.abs(bl))
            ));

            front_right.setPower(fr / max);
            back_right.setPower(br / max);
            front_left.setPower(fl / max);
            back_left.setPower(bl / max);

            // limelight data reading below.
            // "A" button - red april tag, "B" button - blue april tag
            if (gamepad1.a) {
                limelight.pipelineSwitch(0);

            }
            if (gamepad1.b) {
                limelight.pipelineSwitch(1);
            }

            LLResult result = limelight.getLatestResult(); // brings the data from the camera to the control hub.

            // Math.abs(result.getTx() * (0.5/24)) ----> equation to get the Tx (distance to 0) and adjust the speed
            // based on the distance away
            if (gamepad1.y) {
                if (result.isValid()){
                    if ((result.getTx() <= 0)){
                        front_right.setPower(-Math.abs(result.getTx() * (0.5/24)));
                        front_left.setPower(Math.abs(result.getTx() * (0.5/24)));
                        back_right.setPower(-Math.abs(result.getTx() * (0.5/24)));
                        back_left.setPower(Math.abs(result.getTx() * (0.5/24)));
                    }else{
                        front_right.setPower(Math.abs(result.getTx() * (0.5/24)));
                        front_left.setPower(-Math.abs(result.getTx() * (0.5/24)));
                        back_right.setPower(Math.abs(result.getTx() * (0.5/24)));
                        back_left.setPower(-Math.abs(result.getTx() * (0.5/24)));
                    }
                }
            }

            // telemetry that display data on the driver hub.
            telemetry.addData("Target Found", result.isValid());
            telemetry.addData("tx (degrees left/right)", result.getTx());
            telemetry.addData("ty (degrees up/down)", result.getTy());
            telemetry.addData("ta (target area %)", result.getTa());

            telemetry.setMsTransmissionInterval(25); // sends to driver hub every 25ms.
            telemetry.update(); // actually sends the data.

            // enter code below

        }
    }
}