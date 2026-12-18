package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class MecanumDrive {

    private DcMotor frontLeftMotor, frontRightMotor, backLeftMotor, backRightMotor;
    private IMU imu;
    //setting imu for field centric drive
    public void init(HardwareMap hwMap) {
        frontLeftMotor = hwMap.get(DcMotor.class, "frontLeftMotor");
        frontRightMotor = hwMap.get(DcMotor.class,"frontRightMotor");
        backLeftMotor = hwMap.get(DcMotor.class, "backLeftMotor");
        backRightMotor = hwMap.get(DcMotor.class, "backRightMotor");

        // setting direction to reverse
        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);

        // setting run with encoder mode (can also use run to position)
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        imu=hwMap.get(IMU.class, "imu");

        RevHubOrientationOnRobot RevOrientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                //   change up for where the logo is facing  ^
                RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD
        );
        //   change Forward for where the usb is facing  ^

        imu.initialize(new IMU.Parameters(RevOrientation));
    }

    public void drive(double forward, double strafe, double rotate) {
        double frontleftPower = forward + strafe + rotate;
        double frontRightMotorPower = forward - strafe - rotate;
        double backLeftMotorPower = forward - strafe + rotate;
        double backRightMotorPower = forward +strafe - rotate;

        double maxPower = 1.0;
        // max power
        double maxSpeed = 1.0;
        // change if kids driving (outreach)

        maxPower = Math.max(maxPower, Math.abs(frontleftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightMotorPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftMotorPower));
        maxPower = Math.max(maxPower, Math.abs(backRightMotorPower));

        frontLeftMotor.setPower(maxSpeed * (frontleftPower / maxPower));
        frontRightMotor.setPower(maxSpeed * (frontRightMotorPower / maxPower));
        backLeftMotor.setPower(maxSpeed * (backLeftMotorPower / maxPower));
        backRightMotor.setPower(maxSpeed * (backRightMotorPower / maxPower));
    }

    public void driveFieldRelative(double forward, double strafe, double rotate) {
        double theta = Math.atan2(forward, strafe);
        double r = Math.hypot(strafe, forward);

        theta = AngleUnit.normalizeRadians(theta -
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));

        double newForward = r * Math.sin(theta);
        double newStrafe = r * Math.cos(theta);

        this.drive(newForward, newStrafe, rotate);
    }
}