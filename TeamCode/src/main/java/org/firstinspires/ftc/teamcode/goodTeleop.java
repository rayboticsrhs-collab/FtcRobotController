package org.firstinspires.ftc.teamcode;

// Mecanum Drive with Inverted Strafe, Half Drive Power, Separate Turn/Drive Slew Rates, and Ratchet Hold

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "goodTeleop")
public class goodTeleop extends LinearOpMode {

    // --- Hardware declarations ---
    DcMotorEx frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive, intakeMotor, retractMotor;

    Servo blastOff;

    Servo rampServo;
    TouchSensor limitSwitch;

    // --- Drive & Intake Constants ---
    static final double MAX_VELOCITY_TICKS = 2300.0;        // Drive motor max ticks/sec (312 RPM Yellow Jacket)
    static final double DRIVE_POWER_MULTIPLIER = 1;       // Scales all 4 drive motors to 50% speed (change to 1.0 for full speed)
    static final double INTAKE_MAX_VELOCITY_TICKS = 1200.0;  // Intake motor max ticks/sec

    // Drive & Strafe Slew Rates (smooth ramp for GT2 belts)
    static final double MAX_ACCEL_PER_SEC = 2.0;            // Forward/strafe ramp-up rate
    static final double MAX_DECEL_PER_SEC = 2;            // Forward/strafe braking rate

    // Turning Slew Rates (higher values = shorter curve & snappier turning)
    static final double TURN_ACCEL_PER_SEC = 5;           // Turn ramp-up rate (~0.17s to full turn speed)
    static final double TURN_DECEL_PER_SEC = 5;           // Turn stopping rate (~0.12s to stop spinning)

    // --- Servo Positions ---
    static final double SERVO_ENGAGED  = 0.05;              // Clutch engaged for retraction
    static final double SERVO_RELEASED = 0.2;               // Clutch released to fire
    static final double RAMP_UP = 0;
    static final double RAMP_DOWN = 0.69420;
    // --- Timing Constants (seconds) ---
    static final double FIRE_LAUNCH_DELAY   = 0.4;          // Time servo stays at 0.2 so clutch releases & arm launches clear of switch
    static final double CLUTCH_ENGAGE_DELAY = 0.20;         // Time motor waits after servo commands 0.08 so clutch locks before spinning

    // --- Failsafe Encoder Limit ---
    static final int MAX_FULL_RETRACT_TICKS = 1300;         // Failsafe: Max ticks allowed during full pull-down

    boolean rampDown = false;
    boolean lastGamepad2Y = false;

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

    RetractState retractState = RetractState.IDLE;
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
        retractMotor    = hardwareMap.get(DcMotorEx.class, "retractMotor");
        blastOff        = hardwareMap.get(Servo.class, "blastOff");
        rampServo       = hardwareMap.get(Servo.class, "rampServo");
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

        blastOff.setPosition(SERVO_ENGAGED);
        rampServo.setPosition(RAMP_UP);

        telemetry.addLine("Ready! Check NC Limit Switch below before pressing START:");
        while (!isStarted() && !isStopRequested()) {
            telemetry.addData("NC Limit Switch", limitSwitch.isPressed() ? "AT REST / UP (true)" : "TRIPPED / DOWN (false)");
            telemetry.update();
        }

        waitForStart();

        loopTimer.reset();
        retractTimer.reset();

        // --- 4) Main control loop ---
        while (opModeIsActive()) {

            double deltaTime = loopTimer.seconds();
            loopTimer.reset();

            double maxDriveAccel = MAX_ACCEL_PER_SEC * deltaTime;
            double maxDriveDecel = MAX_DECEL_PER_SEC * deltaTime;
            double maxTurnAccel  = TURN_ACCEL_PER_SEC * deltaTime;
            double maxTurnDecel  = TURN_DECEL_PER_SEC * deltaTime;

            // Gamepad 1 Drive Code with deadzones (strafe X is inverted)
            double targetY  = Math.abs(gamepad1.left_stick_y)  < 0.05 ? 0 : gamepad1.left_stick_y;
            double targetX  = Math.abs(gamepad1.left_stick_x)  < 0.05 ? 0 : -gamepad1.left_stick_x;
            double targetRX = Math.abs(gamepad1.right_stick_x) < 0.05 ? 0 : gamepad1.right_stick_x;

            // --- 5) Ramp drive (Y/X) and turning (RX) separately ---
            currentY  = rampPower(currentY,  targetY,  maxDriveAccel, maxDriveDecel);
            currentX  = rampPower(currentX,  targetX,  maxDriveAccel, maxDriveDecel);
            currentRX = rampPower(currentRX, targetRX, maxTurnAccel,  maxTurnDecel);

            // --- 6) Mecanum drive math ---
            double fl = currentY - currentX - currentRX;
            double bl = currentY + currentX - currentRX;
            double fr = currentY + currentX + currentRX;
            double br = currentY - currentX + currentRX;

            // --- 7) Normalize ratios ---
            double max = Math.max(1.0, Math.max(
                    Math.abs(fl),
                    Math.max(Math.abs(bl),
                            Math.max(Math.abs(fr), Math.abs(br)))
            ));
            fl /= max;
            bl /= max;
            fr /= max;
            br /= max;

            // --- 8) Apply half-power velocity to all 4 Drive Motors ---
            frontLeftDrive.setVelocity(fl * MAX_VELOCITY_TICKS * DRIVE_POWER_MULTIPLIER);
            backLeftDrive.setVelocity(bl * MAX_VELOCITY_TICKS * DRIVE_POWER_MULTIPLIER);
            frontRightDrive.setVelocity(fr * MAX_VELOCITY_TICKS * DRIVE_POWER_MULTIPLIER);
            backRightDrive.setVelocity(br * MAX_VELOCITY_TICKS * DRIVE_POWER_MULTIPLIER);

            // --- 9) Mechanism Controls ---
            updateCatapultAndRetract(gamepad2.x, gamepad2.b, gamepad2.right_trigger);
            updateIntake(gamepad2.left_trigger, gamepad2.left_bumper);

            // --- 10) Diagnostic Telemetry ---
            telemetry.addData("Catapult State", retractState);
            telemetry.addData("Clutch Servo Target", blastOff.getPosition());
            telemetry.addData("NC Limit Switch", limitSwitch.isPressed() ? "AT REST / UP (true)" : "TRIPPED / DOWN (false)");
            telemetry.addData("Retract Ticks Moved", Math.abs(retractMotor.getCurrentPosition() - retractStartTicks));
            telemetry.addData("Safety Status", safetyStatus);
            telemetry.addData("Intake State", isCatapultUpOrRetracting() ? "LOCKED OFF" : (intakeMotorOn ? "ON" : "OFF"));
            // --- 9) Mechanism Controls ---
            updateCatapultAndRetract(gamepad2.x, gamepad2.b, gamepad2.right_trigger);
            updateIntake(gamepad2.left_trigger, gamepad2.left_bumper);
            updateRamp(gamepad2.y);

// --- 10) Diagnostic Telemetry ---
            telemetry.addData("Catapult State", retractState);
            telemetry.addData("Clutch Servo Target", blastOff.getPosition());
            telemetry.addData("Ramp Position", rampDown ? "DOWN (" + RAMP_DOWN + ")" : "UP (" + RAMP_UP + ")");
            telemetry.update();

            idle();
        }
    }

    private double rampPower(double current, double target, double maxAccelStep, double maxDecelStep) {
        double delta = target - current;
        boolean isDecelerating = (Math.abs(target) < Math.abs(current))
                || (current != 0.0 && Math.signum(target) != Math.signum(current));
        double stepLimit = isDecelerating ? maxDecelStep : maxAccelStep;
        return current + Range.clip(delta, -stepLimit, stepLimit);
    }

    private boolean isCatapultUpOrRetracting() {
        return retractState != RetractState.IDLE;
    }

    private void updateRamp(boolean toggleButtonPressed) {
        boolean togglePressedEdge = toggleButtonPressed && !lastGamepad2Y;
        lastGamepad2Y = toggleButtonPressed;

        if (togglePressedEdge) {
            rampDown = !rampDown;
            rampServo.setPosition(rampDown ? RAMP_DOWN : RAMP_UP);
        }
    }

    private void updateIntake(double leftTriggerValue, boolean reverseButtonHeld) {
        boolean currentLeftTriggerPressed = leftTriggerValue > 0.5;
        boolean triggerRisingEdge = currentLeftTriggerPressed && !lastLeftTriggerPressed;
        lastLeftTriggerPressed = currentLeftTriggerPressed;

        if (isCatapultUpOrRetracting()) {
            intakeMotorOn = false;
            if (reverseButtonHeld) {
                intakeMotor.setVelocity(-INTAKE_MAX_VELOCITY_TICKS);
            } else {
                intakeMotor.setVelocity(0.0);
            }
            return;
        }

        if (triggerRisingEdge) {
            intakeMotorOn = !intakeMotorOn;
        }

        if (reverseButtonHeld) {
            intakeMotorOn = false;
            intakeMotor.setVelocity(-INTAKE_MAX_VELOCITY_TICKS);
        } else if (intakeMotorOn) {
            intakeMotor.setVelocity(INTAKE_MAX_VELOCITY_TICKS);
        } else {
            intakeMotor.setVelocity(0.0);
        }
    }

    private void updateCatapultAndRetract(boolean fireButtonPressed, boolean overrideButtonPressed, double rightTriggerValue) {
        boolean firePressedEdge = fireButtonPressed && !lastGamepad2X;
        lastGamepad2X = fireButtonPressed;

        boolean overridePressedEdge = overrideButtonPressed && !lastGamepad2B;
        lastGamepad2B = overrideButtonPressed;

        boolean currentRightTriggerPressed = rightTriggerValue > 0.5;
        boolean rightTriggerPressedEdge = currentRightTriggerPressed && !lastRightTriggerPressed;
        lastRightTriggerPressed = currentRightTriggerPressed;

        // Gamepad2 B: Emergency reset & manual clutch toggle (0.08 <-> 0.2)
//        if (overridePressedEdge) {
//            retractMotor.setPower(0.0);
//            retractState = RetractState.IDLE;
//            manualClutchReleased = !manualClutchReleased;
//            blastOff.setPosition(manualClutchReleased ? SERVO_RELEASED : SERVO_ENGAGED);
//            safetyStatus = manualClutchReleased ? "MANUAL CLUTCH OPEN" : "MANUAL CLUTCH CLOSED";
//            return;
//        }

        // Gamepad2 X: Automatic Fire -> Wait -> Engage Clutch -> Retract
        if (firePressedEdge && !isCatapultUpOrRetracting()) {
            retractMotor.setPower(0.0);
            manualClutchReleased = false;
            blastOff.setPosition(SERVO_RELEASED);
            intakeMotorOn = false;
            safetyStatus = "FIRING...";
            retractTimer.reset();
            retractState = RetractState.FIRING_WAIT;
            return;
        }

        int ticksMoved = Math.abs(retractMotor.getCurrentPosition() - retractStartTicks);

        switch (retractState) {
            case IDLE:
                retractMotor.setPower(0.0);
                if (rightTriggerPressedEdge) {
                    manualClutchReleased = false;
                    safetyStatus = "MANUAL RETRACT";
                    blastOff.setPosition(SERVO_ENGAGED);
                    retractTimer.reset();
                    retractState = RetractState.ENGAGING_CLUTCH;
                }
                break;

            case FIRING_WAIT:
                retractMotor.setPower(0.0);
                blastOff.setPosition(SERVO_RELEASED);
                if (retractTimer.seconds() >= FIRE_LAUNCH_DELAY) {
                    blastOff.setPosition(SERVO_ENGAGED);
                    retractTimer.reset();
                    retractState = RetractState.ENGAGING_CLUTCH;
                }
                break;

            case ENGAGING_CLUTCH:
                retractMotor.setPower(0.0);
                blastOff.setPosition(SERVO_ENGAGED);
                if (retractTimer.seconds() >= CLUTCH_ENGAGE_DELAY) {
                    retractStartTicks = retractMotor.getCurrentPosition();

                    if (!limitSwitch.isPressed()) {
                        // Switch is STILL pressed at the bottom (catapult didn't leave the switch!)
                        safetyStatus = "WARN: Switch stayed tripped (did clutch release?)";
                        intakeMotorOn = true;
                        retractState = RetractState.IDLE;
                    } else {
                        safetyStatus = "RETRACTING...";
                        retractState = RetractState.RUNNING_TO_SWITCH;
                    }
                }
                break;

            case RUNNING_TO_SWITCH:
                blastOff.setPosition(SERVO_ENGAGED);
                if (!limitSwitch.isPressed()) {
                    // Catapult reached full retraction -> shut off motor, turn intake on, hold on ratchet
                    retractMotor.setPower(0.0);
                    intakeMotorOn = true;
                    safetyStatus = "OK (RETRACTED)";
                    retractState = RetractState.IDLE;
                } else if (ticksMoved >= MAX_FULL_RETRACT_TICKS) {
                    retractMotor.setPower(0.0);
                    safetyStatus = "TRIPPED: >" + MAX_FULL_RETRACT_TICKS + " ticks!";
                    retractState = RetractState.IDLE;
                } else {
                    retractMotor.setPower(1.0);
                }
                break;
        }
    }
}