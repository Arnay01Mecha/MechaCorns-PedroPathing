package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "FieldMechDrive")
public class MechanumFieldOrienatedOpMode extends OpMode {
    MecanumDrive drive = new MecanumDrive();
    double forward, strafe, rotate;

    public void init() {
        drive.init(hardwareMap);
    }

    @Override
    public void loop() {
        forward = gamepad1.left_stick_y;
        /// If inverted change to -gamepad1ggg
        strafe  = -gamepad1.left_stick_x;
        rotate  = gamepad1.right_stick_x;

        drive.driveFieldRelative(forward, strafe, rotate);
    }
}