package org.firstinspires.ftc.teamcode;
//where the stuff is comming from
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

//type of opmode
@Autonomous
public class Autonomous_Limelight extends LinearOpMode {
    private DcMotor back_left;
    private DcMotor front_left;
    private DcMotor front_right;
    private DcMotor back_right;
    private ElapsedTime game_time = new ElapsedTime();
    //stops the code if there are any errors
    @Override
    //runs when you press INIT
    public void runOpMode() {
        DcMotor back_right = hardwareMap.get(DcMotor.class, "back_right");
        DcMotor front_right = hardwareMap.get(DcMotor.class, "front_right");
        DcMotor front_left = hardwareMap.get(DcMotor.class, "front_left");
        DcMotor back_left = hardwareMap.get(DcMotor.class, "back_left");

        back_left.setDirection(DcMotor.Direction.REVERSE);
        front_left.setDirection(DcMotor.Direction.REVERSE);

        //sets the name of the limelight and connects it to the limelight name in the configuration
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");

        //sets/switchs the current limelight pipeline
        limelight.pipelineSwitch(0);
        limelight.start();

        //waits until play is pressed
        waitForStart();
        game_time.reset();
        //loops code while opmode is running
        while (opModeIsActive()){

            //gets the latest data from the limelight
            LLResult result = limelight.getLatestResult();

            if (game_time.seconds() < 2){
                back_right.setPower(-.25);
                front_right.setPower(-.25);
                back_left.setPower(-.25);
                front_left.setPower(-.25);
            }
            back_right.setPower(0);
            front_right.setPower(0);
            back_left.setPower(0);
            front_left.setPower(0);

            if (game_time.seconds() > 2 && (!result.isValid())){
                back_right.setPower(0.25);
                front_right.setPower(0.25);
                back_left.setPower(-.25);
                front_left.setPower(-.25);
            }
            back_right.setPower(0);
            front_right.setPower(0);
            back_left.setPower(0);
            front_left.setPower(0);

            if (result.isValid() && (result.getTx() < 0)){
                back_right.setPower(Math.abs(result.getTx()) * (0.25 / 24));
                front_right.setPower(Math.abs(result.getTx()) * (0.25 / 24));
                back_left.setPower(Math.abs(result.getTx()) * (-0.25 / 24));
                front_left.setPower(Math.abs(result.getTx()) * (-0.25 / 24));
            }
            back_right.setPower(0);
            front_right.setPower(0);
            back_left.setPower(0);
            front_left.setPower(0);


            //shows certain data on the control hub

            telemetry.addData("Time", game_time.seconds());
            telemetry.addData("AprilTag Found!", result.isValid());

            telemetry.setMsTransmissionInterval(25); //set the ms before the telemetry update
            telemetry.update(); //updates/sends new data to the control hub
        }
    }
}