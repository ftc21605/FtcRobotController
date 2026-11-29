
package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.Intake;

@TeleOp(name = "Test: Intake Test", group = "Test")
//@Disabled
public class IntakeTest extends LinearOpMode {

    Intake intake = new Intake(this);

    @Override
    public void runOpMode() {

        intake.init();
        telemetry.addData(">", "Press Start to run.");
        telemetry.update();
        waitForStart();


        // Scan servo till stop pressed.
        while (opModeIsActive()) {
            double power = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            intake.spin(power);
            telemetry.addData("Intake power", "%5.2f", power);
            telemetry.update();

        }

        // Signal done;
        telemetry.addData(">", "Done");
        telemetry.update();
    }
}
