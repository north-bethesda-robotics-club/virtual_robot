package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

/*
 * Runs two continuous rotation servos at full speed in opposite directions, for testing.
 * They start spinning when you press Start and stop when you press Stop.
 *
 * This file is in TeamCode/robot, so it runs in the simulator AND gets deployed
 * to the Control Hub. Only use FTC SDK classes here (com.qualcomm.*, org.firstinspires.*),
 * never virtual_robot.* classes.
 */
@TeleOp(name = "Run CRServos", group = "Test")
public class RunCRServo extends LinearOpMode {

    // Change these to test different servos. Names in the GoBuildaNugget26 config:
    //   pollen_transfer, pollen_feeder, nectar_transfer, nectar_feeder
    static final String FORWARD_SERVO_NAME = "pollen_transfer";
    static final String REVERSE_SERVO_NAME = "pollen_feeder";

    @Override
    public void runOpMode() {
        CRServo forwardServo = hardwareMap.get(CRServo.class, FORWARD_SERVO_NAME);
        CRServo reverseServo = hardwareMap.get(CRServo.class, REVERSE_SERVO_NAME);

        telemetry.addData("Status", "Ready - servos spin when you press Start");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            forwardServo.setPower(1.0);
            reverseServo.setPower(-1.0);

            telemetry.addData(FORWARD_SERVO_NAME, "%.1f", forwardServo.getPower());
            telemetry.addData(REVERSE_SERVO_NAME, "%.1f", reverseServo.getPower());
            telemetry.update();
        }

        forwardServo.setPower(0);
        reverseServo.setPower(0);
    }
}
