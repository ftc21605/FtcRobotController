package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

public class Shooter {
    /* Declare OpMode members. */
    private final LinearOpMode myOpMode;   // gain access to methods in the calling OpMode.
    // Define Motor and Servo objects  (Make them private so they can't be accessed externally)
    private DcMotorEx Shooter = null;
    //    private static final double TARGET_RPM = 3000.0; // Example flywheel speed
    private static final double RPM_TOLERANCE = 100.0;
    private static final double MOTOR_REVS_PER_FLYWHEEL_REV = 1.0; // Direct drive
    private static final double ticksPerFlywheelRev = 28.;
    private double targetTicksPerSecond;


    // Define a constructor that allows the OpMode to pass a reference to itself.
    public Shooter(LinearOpMode opmode) {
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
        Shooter = myOpMode.hardwareMap.get(DcMotorEx.class, "shooter");

	//        Shooter.setDirection(DcMotorEx.Direction.FORWARD);
        //Shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
Shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        // ticksPerFlywheelRev = Shooter.getMotorType().getTicksPerRev()
        //         * MOTOR_REVS_PER_FLYWHEEL_REV;
        myOpMode.telemetry.addData(">", "Shooter Initialized");
    }

    public void spin(double rpm) {
	if (rpm > 0)
	    {
	targetTicksPerSecond = rpm * ticksPerFlywheelRev / 60.0;
        Shooter.setVelocity(targetTicksPerSecond);
	    }
	else
	    {
	    Shooter.setPower(0);
	    }
    }
    public double getRPM()
    {
	return Shooter.getVelocity() * 60.0 / ticksPerFlywheelRev;
    }
	
}
