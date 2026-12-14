package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.DriveTrain;
import org.firstinspires.ftc.teamcode.hardware.Intake;
import org.firstinspires.ftc.teamcode.hardware.Shooter;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "DriveIntake", group = "Test")
//@Disabled
public class DriveIntake extends LinearOpMode {

    DriveTrain drive = new DriveTrain(this);
    Intake intake = new Intake(this);
    Shooter shooter = new Shooter(this);
    // Declare OpMode members for each of the 4 motors.
    private final ElapsedTime runtime = new ElapsedTime();
    double intakepower = 0.;
    boolean spitout = false;
    double shooterpower = 0.;
    @Override
    public void runOpMode() {

        // Wait for the game to start (driver presses PLAY)
        drive.init();
	intake.init();
	shooter.init();
        telemetry.addData(">", "Press Start to run");
        telemetry.update();
        waitForStart();
        runtime.reset();

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            double axial = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral = gamepad1.left_stick_x;
            double yaw = gamepad1.right_stick_x * 0.6;
	    telemetry.addData("axial:", "%5.2f", axial);
	    telemetry.addData("lateral:", "%5.2f", lateral);
	    telemetry.addData("yaw:", "%5.2f", yaw);
            drive.driveRobot(axial, lateral, yaw);
	    if (gamepad2.right_trigger > 0)
		{
		    shooterpower = 0;
		}
	    if (gamepad2.left_trigger > 0)
		{
		    spitout = true;
		    intakepower = gamepad2.left_trigger;
		}
	    else
		{
		    if (spitout)
			{
			    intakepower = 0;
			    spitout = false;
			}
		}
	    //double intakepower = -gamepad2.left_trigger; // makes it spin for intaking
	    if (gamepad2.a)
		{
		    //  intakepower = -0.4;
		    shooterpower = 0.9;
		  //   telemetry.addData("left front", "%10d", drive.getLeftFrontDrive().getCurrentPosition());
		//     drive.getLeftFrontDrive().setPower(0.5);
		}
	    if (gamepad2.b)
		{
		    //		    intakepower = -0.3;
		    shooterpower = 0.8;
		    //    drive.getLeftBackDrive().setPower(0.5);
		    //telemetry.addData("left back", "%10d", drive.getLeftBackDrive().getCurrentPosition());
		}
	    if (gamepad2.x)
		{
		    //		    intakepower = -0.5;
		    shooterpower = 0.7;
		    //		    telemetry.addData("right front", "%10d", drive.getRightFrontDrive().getCurrentPosition());
		    //drive.getRightFrontDrive().setPower(0.5);
		}
	    if (gamepad2.y)
		{
		    intakepower = 0.;
		    //		    telemetry.addData("right back", "%10d", drive.getRightBackDrive().getCurrentPosition());
		    //drive.getRightBackDrive().setPower(0.5);
		}
	    //	    if (gamepad2.y)
	    //	{
	    //	    telemetry.addData("right back", "%10d", drive.getRightBackDrive().getCurrentPosition());
	    //	    drive.getRightBackDrive().setPower(0.5);
	    //	}
	    if (gamepad2.left_bumper)
		{
		    intakepower = 0.4;//drive.left_turn_angle(90.);
		}
	    if (gamepad2.right_bumper)
		{
		    //drive.right_turn_angle(90.);
		}
	    intake.spin(intakepower);
	    shooter.spin(shooterpower);
	    telemetry.addData(">", "Press left bumper for 90deg left turn");
	    telemetry.addData(">", "Press right bumper for 90deg right turn");
	    telemetry.addData(">", "Press left trigger for intake");
	    telemetry.addData("Intake Power", "%4.1f", intakepower);
	    telemetry.addData("Shooter Power", "%4.1f", shooterpower);
	    telemetry.addData("left ticks", "%10d", drive.getCurrentLeftFrontPosition());
	    telemetry.update();
        }
    }
}


