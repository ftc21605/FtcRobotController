package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class BallRelease {

    static final double MAX_POS = 0.35;     // Maximum rotational position
    static final double MIN_POS = 0.;     // Minimum rotational position
    /* Declare OpMode members. */
    private final LinearOpMode myOpMode;   // gain access to methods in the calling OpMode.
    // Define Motor and Servo objects  (Make them private so they can't be accessed externally)
    private Servo BallReleaseServo = null;
    private double currpos = 0.; // starting position
    private boolean release = false;
    private ElapsedTime stateTimer = new ElapsedTime();
    static final double duration = 0.4; // seconds between open and closing 
    // Define a constructor that allows the OpMode to pass a reference to itself.
    public BallRelease(LinearOpMode opmode) {
        myOpMode = opmode;
    }

    /**
     * Initialize all the robot's hardware.
     * This method must be called ONCE when the OpMode is initialized.
     * <p>
     * All of the hardware devices are accessed via the hardware map, and initialized.
     */
    public void init() {
        // Define and Initialize Motors (note: need to use reference to actual OpMode).
        BallReleaseServo = myOpMode.hardwareMap.get(Servo.class, "ballrelease");
        myOpMode.telemetry.addData(">", "BallRelease Servo Initialized");
    }

    /**
     * Calculates the left/right motor powers required to achieve the requested
     * robot motions using the input values from the controler.
     * Then sends these power levels to the motors.
     */
    public void lock() {
        // Combine drive and turn for blended motion.
        // Send calculated power to wheels
	currpos = MIN_POS;
        BallReleaseServo.setPosition(currpos);
    }

    public void release() {
        // Combine drive and turn for blended motion.
        // Send calculated power to wheels
	currpos = MAX_POS;
        BallReleaseServo.setPosition(currpos);
    }
    public double currpos() {
        return currpos;
    }
    public void setpos(double pos)
    {
	currpos = pos;
	BallReleaseServo.setPosition(pos);
    }
    public void release_with_timer()
    {
stateTimer.reset();
release();
    }
    public boolean lock_with_timer()
    {
	if (stateTimer.seconds() >= duration)
	    {
		lock();
		return true;
	    }
	return false;
    }
}
