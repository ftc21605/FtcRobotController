package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.BallRelease;

@TeleOp(name = "Test: Ball Release Test", group = "Test")
//@Disabled
public class BallReleaseTest extends LinearOpMode {

    BallRelease ballrelease = new BallRelease(this);
    boolean apushed = false;
    boolean bpushed = false;
    boolean xpushed = false;
    boolean ypushed = false;
    boolean lockagain = false;
    @Override
    public void runOpMode() {
        ballrelease.init();
	sleep(1000);
        telemetry.addData(">", "Press Start to test Ball Release");
        telemetry.update();
        waitForStart();


        // Scan servo till stop pressed.
        while (opModeIsActive()) {

            if (gamepad1.y) {
		if (!ypushed)
		    {
			                ballrelease.release();
					ypushed = true;
		    }
	    }
	    else
		{
		    ypushed = false;
		}
            if (gamepad1.x) {
		if (!xpushed)
		    {
						                ballrelease.lock();
		xpushed = true;
		    }
	    }
	    else
		{
		    xpushed = false;
		}
            if (gamepad1.a) {
		if (!apushed && ! lockagain)
		    {
			                ballrelease.release_with_timer();
					lockagain = true;
		apushed = true;
		    }
	    }
	    else
		{
		    apushed = false;
		}
	    if (lockagain)
		{
		    if (ballrelease.lock_with_timer())
			{
			    lockagain = false;
			}
		}
            if (gamepad1.b) {
		if (!bpushed)
		    {
			                ballrelease.setpos(0.5);
		bpushed = true;
		    }
	    }
	    else
		{
		    bpushed = false;
		}
		    
	    telemetry.addData("currpos:", "%5.2f", ballrelease.currpos());
            telemetry.addData(">", "Press X to lock.");
            telemetry.addData(">", "Press y to release.");
            telemetry.update();

            // Set the servo to the new position and pause;
            //            rotator_servo.setPosition(position);
            //            sleep(CYCLE_MS);
            //idle();
        }

        // Signal done;
        telemetry.addData(">", "Done");
        telemetry.update();
    }
}
