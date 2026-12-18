package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Red Turret Aim", group = "Turret")
public class RedTurretAim extends OpMode {

    // ---------- FIELD SETUP (inches) ----------
    // Origin = robot start. Forward is +X, left is +Y.
    static final Pose START_POSE = new Pose(0, 0, 0);

    // NEAR hive cell: MEASURED. 42 in forward, 52 in to the right of the robot's center at the start.
    static final double NEAR_X = 42.0;
    static final double NEAR_Y = -52.0;

    // FAR hive cell (other end of the hive).
    // TODO: THIS IS AN ESTIMATE. Measure from the start spot to the floor point under
    // the far cell's opening and replace these two numbers.
    static final double FAR_X = 91.5;
    static final double FAR_Y = -52.0;

    // AUTO only switches when the other cell is closer by at least this many inches.
    static final double SWITCH_MARGIN_IN = 6.0;
    // ------------------------------------------

    // ==========================================================
    // TODO: CHANGE THE OUTTAKE (FLYWHEEL) VELOCITY HERE
    // Units are ticks per second. 6000 RPM motor = 28 ticks/rev,
    // so 900 ticks/s is about 1,930 RPM. Raise for a stronger shot,
    // lower for a gentler one. You can also adjust it live with the
    // D-pad up/down (50 per press), then copy the final number here.
    static final double FLYWHEEL_VELOCITY_DEFAULT = 900;
    // ==========================================================

    // Starting values. These can be changed live with the gamepad (see telemetry).
    static final boolean HEADING_INVERTED_DEFAULT = false;   // gamepad1 Y toggles
    static final double TURRET_TRIM_TICKS = -1.0;            // D-pad left/right, 0.25 per press

    // ---------- TURRET ----------
    // Pivot position relative to robot center (inches). Forward +, left +.
    static final double TURRET_FORWARD_OFFSET = -3.0;   // 3 in behind center
    static final double TURRET_LEFT_OFFSET = 0.0;       // on the left-right centerline

    static final boolean TURRET_MOTOR_REVERSED = true;

    // Calibration. Ticks increase as the turret turns CLOCKWISE. 0 = left limit.
    static final double TICKS_FORWARD = 28.5;        // ticks when pointing straight forward
    static final double TICKS_PER_DEGREE = 0.211;    // 57 ticks / 270 degrees
    static final double TICKS_MAX = 57.0;            // ticks at the right limit

    // Turret controller. Faster settings; your earlier tuned values were
    // KP 0.03 and MAX_POWER 0.35 (go back to those if it overshoots).
    static final double TURRET_KP = 0.05;          // power per tick of error
    static final double TURRET_MIN_POWER = 0.14;   // raise if it stalls short of the target
    static final double TURRET_MAX_POWER = 0.6;    // lower for gentler motion
    static final double HOLD_BAND = 0.5;           // stop and hold when within this many ticks
    static final int RESUME_BAND = 1;              // start moving again when error reaches this

    // Lead compensation: aim where the robot will be this many seconds from now.
    // 0 turns it off. Try 0.05 to 0.15.
    static final double LEAD_SECONDS = 0.10;
    static final double VELOCITY_SMOOTHING = 0.3;   // 0..1, higher reacts faster but is noisier
    // ----------------------------

    // ---------- FLYWHEEL ----------
    static final double FLYWHEEL_TOLERANCE = 50;
    static final double FLYWHEEL_TICKS_PER_REV = 28;   // 6000 RPM goBILDA motor
    static final boolean FLYWHEEL_REVERSED = false;
    // ------------------------------

    private Follower follower;
    private DcMotorEx turretSpin, flywheel;
    private boolean turretHolding = false;

    // Live-adjustable values
    private boolean headingInverted = HEADING_INVERTED_DEFAULT;
    private double trimTicks = TURRET_TRIM_TICKS;
    private double flywheelTarget = FLYWHEEL_VELOCITY_DEFAULT;
    private boolean outtakeOn = false;   // toggled by right bumper

    // Target selection: 0 = AUTO (nearest), 1 = force NEAR, 2 = force FAR
    private int targetMode = 0;
    private boolean usingFar = false;

    // Previous button states (so each press counts once)
    private boolean prevY, prevLeft, prevRight, prevUp, prevDown, prevBumper, prevX;

    // Motion estimate for lead compensation
    private boolean haveLast = false;
    private double lastX, lastY, lastH;
    private long lastNanos;
    private double velX = 0, velY = 0, turnRate = 0;   // inches/s, inches/s, radians/s

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        // Turret MUST be at its LEFT limit when you press INIT
        turretSpin = hardwareMap.get(DcMotorEx.class, "turretSpin");
        turretSpin.setDirection(TURRET_MOTOR_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        turretSpin.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretSpin.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // we control power ourselves
        turretSpin.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setDirection(FLYWHEEL_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void init_loop() {
        telemetry.addData("Turret ticks", turretSpin.getCurrentPosition());
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(START_POSE);
        follower.update();
        haveLast = false;
    }

    @Override
    public void loop() {
        // ---- Live adjustments (each press counts once) ----
        boolean y = gamepad1.y, left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean bumper = gamepad1.right_bumper;
        boolean xButton = gamepad1.x;
        if (y && !prevY) {
            headingInverted = !headingInverted;
            haveLast = false;   // avoid a jump in the turn-rate estimate
        }
        if (left && !prevLeft) trimTicks -= 0.25;
        if (right && !prevRight) trimTicks += 0.25;
        if (up && !prevUp) flywheelTarget += 50;
        if (down && !prevDown) flywheelTarget = Math.max(0, flywheelTarget - 50);
        if (bumper && !prevBumper) outtakeOn = !outtakeOn;   // OUTTAKE TOGGLE
        if (xButton && !prevX) targetMode = (targetMode + 1) % 3;   // AUTO -> NEAR -> FAR
        prevY = y; prevLeft = left; prevRight = right;
        prevUp = up; prevDown = down; prevBumper = bumper; prevX = xButton;

        // Heading used for driving and aiming (flipped if headingInverted)
        double rawHeading = follower.pose().heading();
        double hDrive = headingInverted ? -rawHeading : rawHeading;

        // Field-centric drive
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x,
                hDrive
        );
        follower.manual(powers);
        follower.update();

        Pose pose = follower.pose();
        double h = headingInverted ? -pose.heading() : pose.heading();

        // ---- Estimate how fast the robot is moving and turning ----
        long now = System.nanoTime();
        if (haveLast) {
            double dt = (now - lastNanos) / 1e9;
            if (dt > 0.001 && dt < 0.25) {
                double newVx = (pose.x() - lastX) / dt;
                double newVy = (pose.y() - lastY) / dt;
                double newTurn = wrapRad(h - lastH) / dt;
                velX += VELOCITY_SMOOTHING * (newVx - velX);
                velY += VELOCITY_SMOOTHING * (newVy - velY);
                turnRate += VELOCITY_SMOOTHING * (newTurn - turnRate);
            }
        }
        lastX = pose.x();
        lastY = pose.y();
        lastH = h;
        lastNanos = now;
        haveLast = true;

        // Predicted pose a short time ahead (lead compensation)
        double px = pose.x() + velX * LEAD_SECONDS;
        double py = pose.y() + velY * LEAD_SECONDS;
        double ph = h + turnRate * LEAD_SECONDS;

        // Turret pivot position on the field (predicted)
        double pivotX = px + TURRET_FORWARD_OFFSET * Math.cos(ph) - TURRET_LEFT_OFFSET * Math.sin(ph);
        double pivotY = py + TURRET_FORWARD_OFFSET * Math.sin(ph) + TURRET_LEFT_OFFSET * Math.cos(ph);

        // ---- Choose which hive cell to aim at ----
        double distNear = Math.hypot(NEAR_X - pivotX, NEAR_Y - pivotY);
        double distFar = Math.hypot(FAR_X - pivotX, FAR_Y - pivotY);
        if (targetMode == 1) {
            usingFar = false;
        } else if (targetMode == 2) {
            usingFar = true;
        } else {
            // AUTO: switch only when the other one is clearly closer (stops flickering)
            if (usingFar && distNear + SWITCH_MARGIN_IN < distFar) usingFar = false;
            else if (!usingFar && distFar + SWITCH_MARGIN_IN < distNear) usingFar = true;
        }
        double goalX = usingFar ? FAR_X : NEAR_X;
        double goalY = usingFar ? FAR_Y : NEAR_Y;

        // Direction to the hive relative to the robot's front: left (+), right (-), degrees
        double fieldAngle = Math.atan2(goalY - pivotY, goalX - pivotX);
        double robotRelDeg = wrap180(Math.toDegrees(fieldAngle - ph));

        // Angles the turret can reach, relative to the robot's front
        double leftLimitDeg = TICKS_FORWARD / TICKS_PER_DEGREE;                 // left of forward
        double rightLimitDeg = -(TICKS_MAX - TICKS_FORWARD) / TICKS_PER_DEGREE; // right of forward (negative)

        double targetTicksExact;
        if (robotRelDeg <= leftLimitDeg && robotRelDeg >= rightLimitDeg) {
            // Reachable: ticks increase as the turret turns clockwise (toward the right)
            targetTicksExact = TICKS_FORWARD - robotRelDeg * TICKS_PER_DEGREE + trimTicks;
        } else {
            // In the dead zone: go to whichever limit is closer
            double toLeft = Math.abs(wrap180(robotRelDeg - leftLimitDeg));
            double toRight = Math.abs(wrap180(robotRelDeg - rightLimitDeg));
            targetTicksExact = (toLeft < toRight) ? 0.0 : TICKS_MAX;
        }
        int targetTicks = (int) Math.round(targetTicksExact);
        targetTicks = Math.max(0, Math.min((int) TICKS_MAX, targetTicks));

        // Turret controller with a hold zone so it doesn't hunt back and forth
        int current = turretSpin.getCurrentPosition();
        int error = targetTicks - current;
        if (Math.abs(error) <= HOLD_BAND) {
            turretHolding = true;
        } else if (Math.abs(error) >= RESUME_BAND) {
            turretHolding = false;
        }

        double turretPower = 0;
        if (!turretHolding) {
            double magnitude = Math.max(TURRET_MIN_POWER, TURRET_KP * Math.abs(error));
            magnitude = Math.min(TURRET_MAX_POWER, magnitude);
            turretPower = Math.signum(error) * magnitude;
        }
        // Don't push past the ends of travel
        if (current <= -2 && turretPower < 0) turretPower = 0;
        if (current >= TICKS_MAX + 2 && turretPower > 0) turretPower = 0;
        turretSpin.setPower(turretPower);

        // Outtake: runs if toggled on (right bumper) OR right trigger is held
        boolean outtakeActive = outtakeOn || gamepad1.right_trigger > 0.1;
        flywheel.setVelocity(outtakeActive ? flywheelTarget : 0);
        double flywheelVel = flywheel.getVelocity();
        boolean flywheelReady = outtakeActive
                && Math.abs(flywheelVel - flywheelTarget) < FLYWHEEL_TOLERANCE;

        String modeName = (targetMode == 0) ? "AUTO" : (targetMode == 1 ? "NEAR (forced)" : "FAR (forced)");
        telemetry.addLine("Y = flip heading | X = target mode | D-pad L/R = turret trim | D-pad U/D = flywheel speed");
        telemetry.addLine("Right bumper = toggle outtake | Right trigger = hold outtake");
        telemetry.addData("Target mode", modeName);
        telemetry.addData("Aiming at", usingFar ? "FAR cell" : "NEAR cell");
        telemetry.addData("Distance near / far (in)", "%.1f / %.1f", distNear, distFar);
        telemetry.addData("Pose x / y (inches)", "%.1f / %.1f", pose.x(), pose.y());
        telemetry.addData("Raw heading / used", "%.1f / %.1f",
                Math.toDegrees(pose.heading()), Math.toDegrees(h));
        telemetry.addData("Heading inverted", headingInverted);
        telemetry.addData("Turn rate (deg/s)", "%.0f", Math.toDegrees(turnRate));
        telemetry.addData("Hive angle from front (+left)", "%.1f", robotRelDeg);
        telemetry.addData("Turret trim (ticks)", "%.2f", trimTicks);
        telemetry.addData("Turret target / actual", "%d / %d", targetTicks, current);
        telemetry.addData("Turret power", "%.2f", turretPower);
        telemetry.addData("Outtake toggled on", outtakeOn);
        telemetry.addData("Outtake running", outtakeActive);
        telemetry.addData("Flywheel target (ticks/s)", "%.0f", flywheelTarget);
        telemetry.addData("Flywheel actual (ticks/s)", "%.0f", flywheelVel);
        telemetry.addData("Flywheel RPM", "%.0f", flywheelVel * 60.0 / FLYWHEEL_TICKS_PER_REV);
        telemetry.addData("Flywheel ready", flywheelReady);
        telemetry.update();
    }

    private static double wrap180(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }

    private static double wrapRad(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad <= -Math.PI) rad += 2 * Math.PI;
        return rad;
    }
}