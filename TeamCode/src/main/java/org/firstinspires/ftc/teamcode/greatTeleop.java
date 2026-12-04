package org.firstinspires.ftc.teamcode;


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

    boolean autoReloadCatapult = true;

    private final RaybotRatchet myRatchet;

    //constructor class, pre initialization of variables
    public greatTeleop() {
        myRatchet = new RaybotRatchet();
    }

    String safetyStatus = "OK";


    @Override
    public void init() {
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

        // --- 10) Diagnostic Telemetry ---
        telemetry.addData("Catapult State", myRatchet.getCatapultState());
        telemetry.addData("Clutch Servo Target", myRatchet.getBlastOffPosition());
        telemetry.addData("Ramp Position", myRatchet.getRampState() == RaybotRatchet.RampState.RAMP_DOWN ? "DOWN (" + RaybotRatchet.RAMP_DOWN_POSITION + ")" : "UP (" + RaybotRatchet.RAMP_UP_POSITION + ")");
        telemetry.addData("NC Limit Switch", myRatchet.isLimitSwitchPressed() ? "AT REST / UP (true)" : "TRIPPED / DOWN (false)");
        telemetry.addData("Retract Ticks Moved", Math.abs(myRatchet.getRetractTicksMoved()));
        telemetry.addData("Safety Status", safetyStatus);
        telemetry.addData("Intake State", myRatchet.getIntakeState());
        telemetry.addData("Ratchet Safety Status", myRatchet.getSafetyStatus());
        telemetry.update();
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
            myRatchet.reverseIntake();
            return;
        }

        if (myRatchet.isCatapultUpOrRetracting()) {
            myRatchet.stopIntake();
            return;
        }

        if (triggerRisingEdge) {
            intakeToggle = !intakeToggle;
        }

        if (intakeToggle) {
            myRatchet.stopIntake();
        } else {
            myRatchet.startIntake();
        }

    }

    private void updateRamp(boolean toggleButtonPressed) {
        boolean togglePressedEdge = toggleButtonPressed && !lastGamepad2Y;
        lastGamepad2Y = toggleButtonPressed;
        if (togglePressedEdge) {
            rampDownToggle = !rampDownToggle;
        }
        if (rampDownToggle) {
            myRatchet.MoveRampDown();
        } else {
            myRatchet.moveRampUp();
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
            myRatchet.fireCatapult();
            myRatchet.stopIntake();
            autoReloadCatapult = false;
            return;
        }

        // Gamepad2 X: Automatic Fire -> Wait -> Engage Clutch -> Retract -> start intake
        if (firePressedEdge && !myRatchet.isCatapultUpOrRetracting()) {
            myRatchet.fireCatapult();
            return;
        }

        if(rightTriggerPressedEdge){
            autoReloadCatapult = true;
            return;
        }

        if(autoReloadCatapult){
            myRatchet.reloadCatapult();
            myRatchet.startIntake();
        }

    }
}