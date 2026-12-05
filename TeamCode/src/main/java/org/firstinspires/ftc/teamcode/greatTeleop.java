package org.firstinspires.ftc.teamcode;


import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "greatTeleop")
public class greatTeleop extends OpMode {


    // --- Toggle & State Variables ---
    boolean lastGamepad2Y = false;

    boolean lastLeftTriggerPressed = false;

    boolean lastGamepad2X = false;
    boolean lastGamepad2B = false;
    boolean lastRightTriggerPressed = false;

    boolean rampDownToggle = false;
    boolean intakeToggle = false;

    private final RaybotRatchet myRatchet;

    //constructor class, pre initialization of variables
    public greatTeleop() {
        myRatchet = new RaybotRatchet();
    }

    @Override
    public void init() {
        Scheduler.reset();
        myRatchet.initRatchet(
                hardwareMap,
                "frontLeftDrive",
                "frontRightDrive",
                "backLeftDrive",
                "backRightDrive",
                "intakeMotor",
                "retractMotor",
                "blastOff",
                "rampServo",
                "limitSwitch");
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Ready! Check NC Limit Switch below before pressing START:");
        telemetry.addData("NC Limit Switch", myRatchet.isLimitSwitchPressed() ? "PRESSED / DOWN (false)" : "AT REST / UP (true)");
        telemetry.update();
    }

    @Override
    public void start() {
        myRatchet.start();
    }

    @Override
    public void loop() {
        // Drive Controls
        myRatchet.teleOpDrive(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        // --- 9) Mechanism Controls ---
        updateCatapultAndRetract(gamepad2.x, gamepad2.b, gamepad2.right_trigger);
        updateIntake(gamepad2.left_trigger, gamepad2.left_bumper);
        updateRamp(gamepad2.y);

        Scheduler.execute();
        // --- 10) Diagnostic Telemetry ---
        telemetry.addData("Catapult State", myRatchet.getCatapultState());
        telemetry.addData("Clutch Servo Target", myRatchet.getBlastOffPosition());
        telemetry.addData("Ramp Position", myRatchet.getRampState() == RaybotRatchet.RampState.RAMP_DOWN ? "DOWN (" + RaybotRatchet.RAMP_DOWN_POSITION + ")" : "UP (" + RaybotRatchet.RAMP_UP_POSITION + ")");
        telemetry.addData("isLimitSwitchPressed()", myRatchet.isLimitSwitchPressed());
        telemetry.addData("Retract Ticks Moved", Math.abs(myRatchet.getRetractTicksMoved()));
        telemetry.addData("Intake State", myRatchet.getIntakeState());
        telemetry.addData("Ratchet Safety Status", myRatchet.getSafetyStatus());
        telemetry.update();
    }

    @Override
    public void stop() {
        myRatchet.stopCatapult();
        Scheduler.reset();
    }

    /**
     * Button logic to determine what the intake should do
     *
     * @param leftTriggerValue  left trigger value
     * @param reverseButtonHeld reverse button held
     */
    private void updateIntake(double leftTriggerValue, boolean reverseButtonHeld) {
        boolean currentLeftTriggerPressed = leftTriggerValue > 0.5;
        boolean triggerRisingEdge = currentLeftTriggerPressed && !lastLeftTriggerPressed;
        lastLeftTriggerPressed = currentLeftTriggerPressed;

        if (reverseButtonHeld) {
            schedule(myRatchet.reverseIntake());
            return;
        }

        if (!myRatchet.isCatapultReadyToFire()) {
            schedule(myRatchet.stopIntake());
            return;
        }

        if (triggerRisingEdge) {
            intakeToggle = !intakeToggle;
        }

        if (intakeToggle) {
            schedule(myRatchet.startIntake());
        } else {
            schedule(myRatchet.stopIntake());
        }

    }

    private void updateRamp(boolean toggleButtonPressed) {
        boolean togglePressedEdge = toggleButtonPressed && !lastGamepad2Y;
        lastGamepad2Y = toggleButtonPressed;
        if (togglePressedEdge) {
            rampDownToggle = !rampDownToggle;
        }
        if (rampDownToggle) {
            schedule(myRatchet.deployRamp());
        } else {
            schedule(myRatchet.retractRamp());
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

        // Gamepad2 B: Emergency reset, basically fire the catapult
        if (overridePressedEdge) {
            schedule(
                    myRatchet.fireCatapult(true),
                    myRatchet.stopIntake()
            );
            return;
        }

        // Gamepad2 X: Fire, then reload; the intake toggle resumes when ready.
        if (firePressedEdge) {
            schedule(myRatchet.fireAndReloadCatapult());
            return;
        }

        if (rightTriggerPressedEdge) {
            schedule(myRatchet.retractCatapult());
            return;
        }


    }
}