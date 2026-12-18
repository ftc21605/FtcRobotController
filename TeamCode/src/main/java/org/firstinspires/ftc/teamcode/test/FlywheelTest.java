package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Flywheel Velocity Test")
public class FlywheelTest extends OpMode {
    private static final double TARGET_RPM = 2000.0; // Example flywheel speed
    private static final double RPM_TOLERANCE = 100.0;
    private static final double MOTOR_REVS_PER_FLYWHEEL_REV = 1.0; // Direct drive

    private DcMotorEx shooter;
    private double ticksPerFlywheelRev;
    private double targetTicksPerSecond;

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

	//        ticksPerFlywheelRev = shooter.getMotorType().getTicksPerRev()
        //        * MOTOR_REVS_PER_FLYWHEEL_REV;
	ticksPerFlywheelRev = 28.;
        targetTicksPerSecond = TARGET_RPM * ticksPerFlywheelRev / 60.0;
    }

    @Override
    public void loop() {
        boolean spinUp = gamepad1.right_bumper;
        if (spinUp) {
            shooter.setVelocity(targetTicksPerSecond);
        } else {
            shooter.setPower(0);
        }

        double actualRpm = shooter.getVelocity() * 60.0 / ticksPerFlywheelRev;
        boolean readyToFeed = spinUp
                && Math.abs(TARGET_RPM - actualRpm) <= RPM_TOLERANCE;

        telemetry.addData("Target RPM", "%.0f", spinUp ? TARGET_RPM : 0.0);
        telemetry.addData("Actual RPM", "%.0f", actualRpm);
        telemetry.addData("Ready to feed", readyToFeed);
double ticksPerSecond = shooter.getVelocity();
telemetry.addData("Encoder ticks/s", "%.1f", ticksPerSecond);
telemetry.addData("Flywheel RPM", "%.0f", ticksPerSecond * 60.0 / 28.0);
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.setPower(0);
    }
}
