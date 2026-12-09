//Autonomous_Tip_Sense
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
public class Autonomous_Tip_Sense extends LinearOpMode {
    private DcMotor back_left;
    private double ticksPerRev;
    private DcMotor front_left;
    private DcMotor front_right;
    private DcMotor back_right;

    int aprilTagNumber;


    //stops the code if there are any errors
    @Override
    //runs when you press INIT
    public void runOpMode() {
        DcMotor back_right = hardwareMap.get(DcMotor.class, "back_right");
        back_right.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        ticksPerRev = back_right.getMotorType().getTicksPerRev();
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

        aprilTagNumber = 1; // 0 = scoring   1 = audience

        //waits until play is pressed
        waitForStart();
        //loops code while opmode is running
        while (opModeIsActive()){

            LLResult result = limelight.getLatestResult();

            //runs when the hive is flipped (the limelight will lose site of the Apriltags)
            if (!result.isValid()){

                limelight.pipelineSwitch(4);

                //moves to the other side
                if (getMotorRevs() <= 10) {
                    back_right.setPower(.5);
                    front_right.setPower(.5);
                    back_left.setPower(.5);
                    front_left.setPower(.5);
                }
                back_right.setPower(0);
                front_right.setPower(0);
                back_left.setPower(0);
                front_left.setPower(0);

                //starts looking for the april tags on the other side
                if (aprilTagNumber == 0){
                    limelight.pipelineSwitch(1);
                    aprilTagNumber = 1;
                } else {
                    limelight.pipelineSwitch(0);
                    aprilTagNumber = 0;
                }
                //turns until it sees the new apriltags
                back_right.setPower(Math.abs(result.getTx()) * (0.25));
                front_right.setPower(Math.abs(result.getTx()) * (0.25));
                back_left.setPower(Math.abs(result.getTx()) * (-0.25));
                front_left.setPower(Math.abs(result.getTx()) * (-0.25));
            }
            //turns until Apriltag is centerd
            if (result.isValid() && result.getTx() >= 0) {
                back_right.setPower(Math.abs(result.getTx()) * (0.25 / 24));
                front_right.setPower(Math.abs(result.getTx()) * (0.25 / 24));
                back_left.setPower(Math.abs(result.getTx()) * (-0.25 / 24));
                front_left.setPower(Math.abs(result.getTx()) * (-0.25 / 24));
            }
            back_right.setPower(0);
            front_right.setPower(0);
            back_left.setPower(0);
            front_left.setPower(0);


            telemetry.addLine("ApriTag");
            telemetry.addData("AprilTag Found!", result.isValid());
            telemetry.addData("AprilTag X", result.getTx());
            telemetry.addData("AprilTag Y", result.getTy());
            telemetry.addData("AprilTag Area", result.getTa());
            telemetry.addLine("motors");
            telemetry.addData("back_right power", back_right.getPower());
            telemetry.addData("front_right power", front_right.getPower());
            telemetry.addData("back_left power", back_left.getPower());
            telemetry.addData("front_left power", front_left.getPower());
            telemetry.addData("motor rotations", getMotorRevs());
            telemetry.update();
        }
    }

    public double getMotorRevs() {
        return  back_right.getCurrentPosition() / ticksPerRev;
    }
}