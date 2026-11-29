package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/*
 * Runs one motor, for testing.
 *
 * This file is in TeamCode/robot, so it runs in the simulator AND gets deployed
 * to the Control Hub. Only use FTC SDK classes here (com.qualcomm.*, org.firstinspires.*),
 * never virtual_robot.* classes.
 *
 * Controls (gamepad1):
 *   left stick up/down - motor power (up is forward)
 */
@TeleOp(name = "Run Motor", group = "Test")
public class RunMotor extends LinearOpMode {

    // Change this to test a different motor. Names in the GoBuildaNugget26 config:
    //   intake_motor, turret_motor, shoot_nectar_motor, shoot_pollen_motor,
    //   front_left_drive, front_right_drive, back_left_drive, back_right_drive
    static final String MOTOR_NAME = "intake_motor";

    @Override
    public void runOpMode() {
        DcMotor motor = hardwareMap.get(DcMotor.class, MOTOR_NAME);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addData("Motor", MOTOR_NAME);
        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double power = -gamepad1.left_stick_y;
            motor.setPower(power);

            telemetry.addData("Motor", MOTOR_NAME);
            telemetry.addData("Power", "%.2f", power);
            telemetry.addData("Encoder", motor.getCurrentPosition());
            telemetry.update();
        }

        motor.setPower(0);
    }
}
