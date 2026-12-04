package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@Autonomous(name = "SecondAuto", group = "Autonomous")
public class SecondAuto extends LinearOpMode {

    // --- Hardware declarations ---
    DcMotorEx frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive, intakeMotor;
    DcMotor retractMotor;
    Servo blastOff;
    TouchSensor limitSwitch;

    // --- Drive & Intake Constants ---
    final double TICKS_PER_REV = 293.52; // REV UltraPlanetary Motor (approx 10.5:1)
    final double WHEEL_DIAMETER_INCHES = 3.75; // 75mm REV Mecanum wheels
    final double TICKS_PER_INCH = TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_INCHES);
    // Mecanum wheels lose distance when strafing due to roller angles and slip.
    // Tune this multiplier (usually between 1.1 and 1.4) so 24" strafe = 24" actual.
    final double STRAFE_MULTIPLIER = 1.2;
    static final double MAX_VELOCITY_TICKS = 2300.0;        // Drive motor max ticks/sec (312 RPM Yellow Jacket)
    static final double DRIVE_POWER_MULTIPLIER = 1;       // Scales all 4 drive motors to 50% speed (change to 1.0 for full speed)
    static final double INTAKE_MAX_VELOCITY_TICKS = 1000;  // Intake motor max ticks/sec

    // Drive & Strafe Slew Rates (smooth ramp for GT2 belts)
    static final double MAX_ACCEL_PER_SEC = 2.0;            // Forward/strafe ramp-up rate
    static final double MAX_DECEL_PER_SEC = 2;            // Forward/strafe braking rate

    // Turning Slew Rates (higher values = shorter curve & snappier turning)
    static final double TURN_ACCEL_PER_SEC = 5;           // Turn ramp-up rate (~0.17s to full turn speed)
    static final double TURN_DECEL_PER_SEC = 5;           // Turn stopping rate (~0.12s to stop spinning)

    // --- Servo Positions ---
    static final double SERVO_ENGAGED  = 0.05;              // Clutch engaged for retraction
    static final double SERVO_RELEASED = 0.2;               // Clutch released to fire

    // --- Timing Constants (seconds) ---
    static final double FIRE_LAUNCH_DELAY   = 0.4;          // Time servo stays at 0.2 so clutch releases & arm launches clear of switch
    static final double CLUTCH_ENGAGE_DELAY = 0.20;         // Time motor waits after servo commands 0.08 so clutch locks before spinning

    // --- Failsafe Encoder Limit ---
    static final int MAX_FULL_RETRACT_TICKS = 1700;         // Failsafe: Max ticks allowed during full pull-down

    static final
    // Ramped joystick values
    double currentY  = 0.0;
    double currentX  = 0.0;
    double currentRX = 0.0;

    // --- Toggle & State Variables ---
    boolean intakeMotorOn = false;
    boolean lastLeftTriggerPressed = false;

    boolean lastGamepad2X = false;
    boolean lastGamepad2B = false;
    boolean lastRightTriggerPressed = false;
    boolean manualClutchReleased = false;

    private enum RetractState {
        IDLE,              // Resting (either up, or held down by the ratchet)
        FIRING_WAIT,       // Servo released (0.2); motor stopped while catapult launches
        ENGAGING_CLUTCH,   // Servo moving to 0.08; motor stays stopped until clutch physically engages
        RUNNING_TO_SWITCH  // Clutch engaged; pulling catapult down until NC switch trips (!isPressed)
    }

    SecondAuto.RetractState retractState = SecondAuto.RetractState.IDLE;
    int retractStartTicks = 0;
    String safetyStatus = "OK";

    ElapsedTime loopTimer = new ElapsedTime();
    ElapsedTime retractTimer = new ElapsedTime();
    @Override
    public void runOpMode() {

        // --- 1) Hardware mapping ---
        frontLeftDrive  = hardwareMap.get(DcMotorEx.class, "frontLeftDrive");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "frontRightDrive");
        backLeftDrive   = hardwareMap.get(DcMotorEx.class, "backLeftDrive");
        backRightDrive  = hardwareMap.get(DcMotorEx.class, "backRightDrive");
        intakeMotor     = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        retractMotor    = hardwareMap.get(DcMotor.class, "retractMotor");
        blastOff        = hardwareMap.get(Servo.class, "blastOff");
        limitSwitch     = hardwareMap.get(TouchSensor.class, "limitSwitch");

        // --- 2) Motor directions ---
        frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        backRightDrive.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        retractMotor.setDirection(DcMotor.Direction.REVERSE);

        // --- 3) Run modes & zero power behavior ---
        frontLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        retractMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        retractMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        retractMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);



        resetEncoders();

        waitForStart();

        // In LinearOpMode, you don't need a while(opModeIsActive()) loop for a one-time sequence!
        if (opModeIsActive()) {

            autoUpdateCatapultAndRetract();
            sleep(1000);

            fire();
            sleep(1000);

            moveIt(-12, 0.5, 6, 6);
            sleep(1000);

//            turnIt(90, 0.5, 30, 30);
//            sleep(1000);

//            strafeIt(24, 0.5, 6, 6);
//            sleep(750);

//            fire();
//            sleep(1000);
//
//            // Run the retraction motor to the limit switch and move blastOff servo to 0.2
//            fire();
//            sleep(500);
        }
    }

    // Helper method: Averages all 4 encoders to prevent single-wheel slip errors
    private int getAverageTicks() {
        int fl = Math.abs(frontLeftDrive.getCurrentPosition());
        int fr = Math.abs(frontRightDrive.getCurrentPosition());
        int bl = Math.abs(backLeftDrive.getCurrentPosition());
        int br = Math.abs(backRightDrive.getCurrentPosition());
        return (fl + fr + bl + br) / 4;
    }

    // Helper method: Stops all drivetrain motors
    private void stopDrive() {
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
    }

    private void rotateServo(double degrees) {
        double servoPosition = degrees / 180.0 + 0.5;
        blastOff.setPosition(servoPosition);
    }

    // Drive straight (+ forward, - backward)
    private void moveIt(double distanceInInches, double maxPower, double accelDistance, double decelDistance) {
        resetEncoders();

        int targetTicks = (int) (Math.abs(distanceInInches) * TICKS_PER_INCH);
        double direction = Math.signum(distanceInInches); // +1.0 for forward, -1.0 for backward

        while (opModeIsActive() && getAverageTicks() < targetTicks) {
            int currentTicks = getAverageTicks();
            double currentPower;

            // Motion Profile: Acceleration -> Cruise -> Deceleration
            if (currentTicks < accelDistance * TICKS_PER_INCH) {
                currentPower = (currentTicks / (accelDistance * TICKS_PER_INCH)) * maxPower;
            } else if (currentTicks < (targetTicks - decelDistance * TICKS_PER_INCH)) {
                currentPower = maxPower;
            } else {
                double remainingTicks = targetTicks - currentTicks;
                currentPower = (remainingTicks / (decelDistance * TICKS_PER_INCH)) * maxPower;
            }

            // Clamp between minimum stall power (0.15) and maxPower
            currentPower = Range.clip(currentPower, 0.15, maxPower);
            double power = direction * currentPower;

            frontLeftDrive.setPower(power);
            frontRightDrive.setPower(power);
            backLeftDrive.setPower(power);
            backRightDrive.setPower(power);

            telemetry.addData("Move Target", targetTicks);
            telemetry.addData("Current Avg Ticks", currentTicks);
            telemetry.update();
        }

        stopDrive();
    }

    // Strafe (+ right, - left)
    private void strafeIt(double distanceInInches, double maxPower, double accelDistance, double decelDistance) {
        resetEncoders();

        // Apply STRAFE_MULTIPLIER to compensate for roller slippage
        int targetTicks = (int) (Math.abs(distanceInInches) * TICKS_PER_INCH * STRAFE_MULTIPLIER);
        double direction = Math.signum(distanceInInches);

        while (opModeIsActive() && getAverageTicks() < targetTicks) {
            int currentTicks = getAverageTicks();
            double currentPower;

            if (currentTicks < accelDistance * TICKS_PER_INCH) {
                currentPower = (currentTicks / (accelDistance * TICKS_PER_INCH)) * maxPower;
            } else if (currentTicks < (targetTicks - decelDistance * TICKS_PER_INCH)) {
                currentPower = maxPower;
            } else {
                double remainingTicks = targetTicks - currentTicks;
                currentPower = (remainingTicks / (decelDistance * TICKS_PER_INCH)) * maxPower;
            }

            currentPower = Range.clip(currentPower, 0.15, maxPower);
            double power = direction * currentPower;

            frontLeftDrive.setPower(power);
            frontRightDrive.setPower(-power);
            backLeftDrive.setPower(-power);
            backRightDrive.setPower(power);

            telemetry.addData("Strafe Target", targetTicks);
            telemetry.addData("Current Avg Ticks", currentTicks);
            telemetry.update();
        }

        stopDrive();
    }

    // Turn (+ clockwise, - counterclockwise)
    private void turnIt(double degrees, double maxPower, double accelAngle, double decelAngle) {
        final double TICKS_PER_DEGREE = 6.5; // Tune this value, or replace with IMU gyro logic!

        resetEncoders();

        int targetTicks = (int) (Math.abs(degrees) * TICKS_PER_DEGREE);
        double direction = Math.signum(degrees);

        while (opModeIsActive() && getAverageTicks() < targetTicks) {
            int currentTicks = getAverageTicks();
            double currentPower;

            if (currentTicks < accelAngle * TICKS_PER_DEGREE) {
                currentPower = (currentTicks / (accelAngle * TICKS_PER_DEGREE)) * maxPower;
            } else if (currentTicks < (targetTicks - decelAngle * TICKS_PER_DEGREE)) {
                currentPower = maxPower;
            } else {
                double remainingTicks = targetTicks - currentTicks;
                currentPower = (remainingTicks / (decelAngle * TICKS_PER_DEGREE)) * maxPower;
            }

            currentPower = Range.clip(currentPower, 0.15, maxPower);

            // For clockwise (+1): Left wheels go forward (+), Right wheels go backward (-)
            double leftPower = direction * currentPower;
            double rightPower = -direction * currentPower;

            frontLeftDrive.setPower(leftPower);
            backLeftDrive.setPower(leftPower);
            frontRightDrive.setPower(rightPower);
            backRightDrive.setPower(rightPower);

            telemetry.addData("Turn Target", targetTicks);
            telemetry.addData("Current Avg Ticks", currentTicks);
            telemetry.update();
        }

        stopDrive();
    }

    private void resetEncoders() {
        frontLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        sleep(50); // Brief pause to ensure hardware hub registers the reset
    }

    /**
     * Runs retractMotor until the limit switch is triggered (!limitSwitch.isPressed()),
     * includes the 1-rotation safety cutoff, and moves blastOff servo to 0.2.
     */
    private void fire() {
        if (!opModeIsActive()) return;

        if(isCatapultUpOrRetracting()) return;
        // Gamepad2 X: Automatic Fire -> Wait -> Engage Clutch -> Retract
        retractMotor.setPower(0.0);
        blastOff.setPosition(SERVO_RELEASED);
        intakeMotorOn = false;
        safetyStatus = "FIRING...";
        retractTimer.reset();
        retractState = SecondAuto.RetractState.FIRING_WAIT;

        // Give the servo 0.5 seconds to physically reach 0.2
        sleep(500);
    }

    private boolean isCatapultUpOrRetracting() {
        return retractState != SecondAuto.RetractState.IDLE;
    }

    private void autoUpdateCatapultAndRetract() {
        if (!opModeIsActive()) return;

        ElapsedTime safetyTimer = new ElapsedTime();
        int startTicks = retractMotor.getCurrentPosition();
        retractMotor.setPower(0.0);
        int ticksMoved = 0;
        blastOff.setPosition(SERVO_ENGAGED);
        sleep(1000);

        while (limitSwitch.isPressed() ) {
            if (ticksMoved >= MAX_FULL_RETRACT_TICKS) { break;}
            // Catapult reached full retraction -> shut off motor, turn intake on, hold on ratchet
            retractMotor.setPower(1.0);
            intakeMotorOn = true;
            safetyStatus = "OK (RETRACTING)";
            retractState = RetractState.RUNNING_TO_SWITCH;

            ticksMoved = Math.abs(retractMotor.getCurrentPosition() - retractStartTicks);
        }

        retractMotor.setPower(0.0);
        retractState = RetractState.IDLE;
        safetyStatus = "OK (RETRACTED)";
        sleep(500);
    }
}