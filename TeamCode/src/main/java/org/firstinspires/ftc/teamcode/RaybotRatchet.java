package org.firstinspires.ftc.teamcode;


import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
/**
 * Mecanum Drive with Inverted Strafe, Half Drive Power,
 * Separate Turn/Drive Slew Rates, and Ratchet Hold
 */
public class RaybotRatchet {
    // Tuning Constants

    // --- Drive & Intake Constants ---
    static final double MAX_VELOCITY_TICKS = 2300.0;        // Drive motor max ticks/sec (312 RPM Yellow Jacket)
    static final double DRIVE_POWER_MULTIPLIER = 1;         // Scales all 4 drive motors (change to 0.5 for half speed)
    static final double INTAKE_MAX_VELOCITY_TICKS = 700;    // Intake motor max ticks/sec

    // Drive & Strafe Slew Rates (smooth ramp for GT2 belts)
    static final double MAX_ACCELERATION_PER_SEC = 2.0;            // Forward/strafe ramp-up rate
    static final double MAX_DECELERATION_PER_SEC = 2;              // Forward/strafe braking rate

    // Turning Slew Rates (higher values = shorter curve & snappier turning)
    static final double TURN_ACCELERATION_PER_SEC = 5;             // Turn ramp-up rate (~0.17s to full turn speed)
    static final double TURN_DECELERATION_PER_SEC = 5;             // Turn stopping rate (~0.12s to stop spinning)

    // --- Servo Positions ---
    static final double CATAPULT_MOTOR_ENGAGED_SERVO_POSITION = 0.05;              // Clutch engaged for retraction
    static final double CATAPULT_MOTOR_RELEASED_SERVO_POSITION = 0.2;               // Clutch released to fire
    static final int CATAPULT_SERVO_ENGAGE_TIME_MS = 500;
    static final double RAMP_UP_POSITION = 0;
    static final double RAMP_DOWN_POSITION = 0.69420;
    private static final double RAMP_MOVE_TIME_MS = 1000;

    // --- Timing Constants (seconds) ---
    static final double FIRE_LAUNCH_DELAY_MS = 400;          // Time servo stays at 0.2 so clutch releases & arm launches clear of switch
    static final double CLUTCH_ENGAGE_DELAY_MS = 200;         // Time motor waits after servo commands 0.05 so clutch locks before spinning

    // --- Failsafe Encoder Limit ---
    static final int MAX_FULL_RETRACT_TICKS = 1300;         // Failsafe: Max ticks allowed during full pull-down
    static final double MAX_RETRACT_TIME_MS = 1500;

    // --- Hardware declarations ---
    private DcMotorEx
            _frontLeftDrive,
            _frontRightDrive,
            _backLeftDrive,
            _backRightDrive,
            _intakeMotor,
            _retractMotor;

    private Servo _blastOff;
    private Servo _rampServo;
    private TouchSensor _limitSwitch;

    private String _safetyStatus = "OK";
    private final Object _catapultRequirement = new Object();

    ElapsedTime _driveDeltaLoopTimer = new ElapsedTime();
    ElapsedTime _catapultMotorClutchEngageVerificationTimer = new ElapsedTime();

    // keep track of joystick values to ramp accel/decel
    double currentY = 0.0;
    double currentX = 0.0;
    double currentRX = 0.0;

    public enum CatapultState {
        //catapult states
        CATAPULT_NOT_READY,
        CATAPULT_SERVO_ENGAGING,
        CATAPULT_SERVO_ENGAGED,
        CATAPULT_READY_TO_FIRE,
        CATAPULT_LOADING_TO_FIRE,
        CATAPULT_FIRING,
        CATAPULT_FIRED,
    }

    public enum RampState {

        //ramp states
        RAMP_UP,
        RAMP_DOWN,

    }

    public enum IntakeState {
        //intake states

        INTAKE_RUNNING,
        INTAKE_STOPPED,
    }

    public enum MovementState {
        //robot movement states
        MY_RATCHET_IS_MOVING,
        MY_RATCHET_IS_NOT_MOVING,
    }

    private CatapultState _catapultState;
    private RampState _rampState;
    private IntakeState _intakeState;
    private IntakeState _previousIntakeState;
    private MovementState _movementState;


    int retractStartTicks = 0;

    public RaybotRatchet() {
    }


    public void initRatchet(
            HardwareMap hardwareMap,
            String frontLeftDriveName,
            String frontRightDriveName,
            String backLeftDriveName,
            String backRightDriveName,
            String intakeMotorName,
            String retractMotorName,
            String blastOffName,
            String rampServoName,
            String limitSwitchName) {

        // --- 1) Hardware mapping ---
        _frontLeftDrive = hardwareMap.get(DcMotorEx.class, frontLeftDriveName);
        _frontRightDrive = hardwareMap.get(DcMotorEx.class, frontRightDriveName);
        _backLeftDrive = hardwareMap.get(DcMotorEx.class, backLeftDriveName);
        _backRightDrive = hardwareMap.get(DcMotorEx.class, backRightDriveName);

        // --- 2) Motor directions ---
        _frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        _backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        _frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        _backRightDrive.setDirection(DcMotor.Direction.REVERSE);

        // --- 3) Run modes & zero power behavior ---
        _frontLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        _frontRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        _backLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        _backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        _frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        _frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        _backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        _backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        _frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        _frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        _backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        _backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this._movementState = MovementState.MY_RATCHET_IS_NOT_MOVING;

        initMechanisms(hardwareMap, intakeMotorName, retractMotorName, blastOffName, rampServoName, limitSwitchName);
    }

    public void initMechanisms(HardwareMap hardwareMap, String intakeMotorName, String retractMotorName,
                               String blastOffName, String rampServoName, String limitSwitchName) {
        _intakeMotor = hardwareMap.get(DcMotorEx.class, intakeMotorName);
        _retractMotor = hardwareMap.get(DcMotorEx.class, retractMotorName);
        _blastOff = hardwareMap.get(Servo.class, blastOffName);
        _rampServo = hardwareMap.get(Servo.class, rampServoName);
        _limitSwitch = hardwareMap.get(TouchSensor.class, limitSwitchName);

        _intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        _retractMotor.setDirection(DcMotor.Direction.REVERSE);
        _intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        _retractMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        _intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        _retractMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        _intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this._intakeState = IntakeState.INTAKE_STOPPED;
        this._previousIntakeState = _intakeState;


        _retractMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        _blastOff.setPosition(CATAPULT_MOTOR_RELEASED_SERVO_POSITION);
        this._catapultState = CatapultState.CATAPULT_FIRED;

        _rampServo.setPosition(RAMP_UP_POSITION);
        this._rampState = RampState.RAMP_UP;

        _driveDeltaLoopTimer.reset();
        _catapultMotorClutchEngageVerificationTimer.reset();
    }

    public void start() {
        _driveDeltaLoopTimer.reset();
        _catapultMotorClutchEngageVerificationTimer.reset();
    }

    public void stopCatapult() {
        _retractMotor.setPower(0.0);
        _intakeMotor.setVelocity(0.0);
        _blastOff.setPosition(CATAPULT_MOTOR_RELEASED_SERVO_POSITION);
        _catapultState = CatapultState.CATAPULT_FIRED;
    }

    //region Methods for Accessing State Values
    public String getSafetyStatus() {
        return _safetyStatus;
    }

    public CatapultState getCatapultState() {
        return _catapultState;
    }

    public RampState getRampState() {
        return _rampState;
    }

    public IntakeState getIntakeState() {
        return _intakeState;
    }

    public IntakeState getPreviousIntakeState() {
        return _previousIntakeState;
    }

    public MovementState getMovementState() {
        return _movementState;
    }

    /**
     * Returns the current position of the blast off servo
     *
     * @return double
     */
    public double getBlastOffPosition() {
        return _blastOff.getPosition();
    }

    /**
     * Returns the current position of the ramp servo
     *
     * @return double
     */
    public double getRampPosition() {
        return _rampServo.getPosition();
    }

    public boolean isCatapultReadyToFire() {
        return _catapultState == CatapultState.CATAPULT_READY_TO_FIRE;
    }
    /**
     * Returns true if the limit switch is pressed
     *
     * @return boolean true if the limit switch is pressed
     */
    public boolean isLimitSwitchPressed() {
        return !_limitSwitch.isPressed(); // false = pressed
    }


    public double getRetractTicksMoved() {
        return Math.abs(_retractMotor.getCurrentPosition() - retractStartTicks);
    }


    //endregion

    /**
     * Teleop Drive Method with dead zones (strafe X is inverted)
     *
     * @param forwardBackward forward/backward
     * @param strafe          strafe
     * @param turn            turn
     */
    public void teleOpDrive(float forwardBackward, float strafe, float turn) {
        // assume we are going to be moving
        _movementState = MovementState.MY_RATCHET_IS_MOVING;
        double deltaTime = _driveDeltaLoopTimer.seconds();
        _driveDeltaLoopTimer.reset();

        double maxDriveAcceleration = MAX_ACCELERATION_PER_SEC * deltaTime;
        double maxDriveDeceleration = MAX_DECELERATION_PER_SEC * deltaTime;
        double maxTurnAcceleration = TURN_ACCELERATION_PER_SEC * deltaTime;
        double maxTurnDeceleration = TURN_DECELERATION_PER_SEC * deltaTime;

        // Gamepad 1 Drive Code with dead zones (strafe X is inverted)
        double targetY = Math.abs(forwardBackward) < 0.05 ? 0 : forwardBackward;
        double targetX = Math.abs(strafe) < 0.05 ? 0 : strafe;
        double targetRX = Math.abs(turn) < 0.05 ? 0 : turn;

        // --- 5) Ramp drive (Y/X) and turning (RX) separately ---
        currentY = rampPower(currentY, targetY, maxDriveAcceleration, maxDriveDeceleration);
        currentX = rampPower(currentX, targetX, maxDriveAcceleration, maxDriveDeceleration);
        currentRX = rampPower(currentRX, targetRX, maxTurnAcceleration, maxTurnDeceleration);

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

        // --- 8) Apply velocity to all 4 Drive Motors ---
        _frontLeftDrive.setVelocity(fl * MAX_VELOCITY_TICKS * DRIVE_POWER_MULTIPLIER);
        _backLeftDrive.setVelocity(bl * MAX_VELOCITY_TICKS * DRIVE_POWER_MULTIPLIER);
        _frontRightDrive.setVelocity(fr * MAX_VELOCITY_TICKS * DRIVE_POWER_MULTIPLIER);
        _backRightDrive.setVelocity(br * MAX_VELOCITY_TICKS * DRIVE_POWER_MULTIPLIER);
        // if they are all zero, then set state to not moving
        if (fl == 0 && bl == 0 && fr == 0 && br == 0) {
            _movementState = MovementState.MY_RATCHET_IS_NOT_MOVING;
        }
    }

    /**
     * Ramp power for accel/decel
     *
     * @param current      current position
     * @param target       target position
     * @param maxAccelerationStep max acceleration step
     * @param maxDecelerationStep max deceleration step
     * @return double
     */
    private double rampPower(double current, double target, double maxAccelerationStep, double maxDecelerationStep) {
        double delta = target - current;
        boolean isDecelerating = (Math.abs(target) < Math.abs(current))
                || (current != 0.0 && Math.signum(target) != Math.signum(current));
        double stepLimit = isDecelerating ? maxDecelerationStep : maxAccelerationStep;
        return current + Range.clip(delta, -stepLimit, stepLimit);
    }


    /**
     * Fires the catapult only if it is ready to fire and then attempts to reload it.
     */
    public Command fireAndReloadCatapult() {
        return conditional(
                this::isCatapultReadyToFire,
                sequential(fireCatapult(), waitMs(250), retractCatapult()),
                instant(() -> _safetyStatus = "Fire rejected: catapult not ready")
        ).setConflictBehavior(ConflictBehavior.CANCEL);
    }


    //region ROBOT ACTIONS
    private Command setRamp(RampState targetState) {
        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    _rampServo.setPosition(targetState == RampState.RAMP_UP ? RAMP_UP_POSITION : RAMP_DOWN_POSITION);
                })
                .setDone(() -> timer.milliseconds() >= RAMP_MOVE_TIME_MS);
    }
    public Command retractRamp() {
        return setRamp(RampState.RAMP_UP);
    }

    public Command deployRamp() {
        return setRamp(RampState.RAMP_DOWN);
    }

    public Command retractCatapult() {
        ElapsedTime engageTimer = new ElapsedTime();
        ElapsedTime retractTimer = new ElapsedTime();
        boolean[] started = {false};
        boolean[] done = {false};

        return Command.build()
                .setStart(() -> {
                    started[0] = false;
                    done[0] = false;
                    if (_catapultState != CatapultState.CATAPULT_FIRED) {
                        done[0] = true;
                        if (_catapultState != CatapultState.CATAPULT_READY_TO_FIRE) {
                            _safetyStatus = "Retract rejected: catapult not fired";
                        }
                        return;
                    }
                    started[0] = true;
                    _safetyStatus = "OK";
                    _retractMotor.setPower(0.0);
                    _intakeMotor.setVelocity(0.0);
                    _blastOff.setPosition(CATAPULT_MOTOR_ENGAGED_SERVO_POSITION);
                    _catapultState = CatapultState.CATAPULT_SERVO_ENGAGING;
                    engageTimer.reset();
                })
                .setExecute(() -> {
                    if (!started[0] || done[0]) {
                        return;
                    }
                    switch(_catapultState) {
                        case CATAPULT_SERVO_ENGAGING:
                            if(engageTimer.milliseconds() >= CATAPULT_SERVO_ENGAGE_TIME_MS) {
                                retractStartTicks = _retractMotor.getCurrentPosition();
                                if (isLimitSwitchPressed()) {
                                    _catapultState = CatapultState.CATAPULT_READY_TO_FIRE;
                                    done[0] = true;
                                } else {
                                    retractTimer.reset();
                                    _retractMotor.setPower(1.0);
                                    _catapultState = CatapultState.CATAPULT_LOADING_TO_FIRE;
                                }
                            }
                            break;
                        case CATAPULT_LOADING_TO_FIRE:
                            if (isLimitSwitchPressed()) {
                                _retractMotor.setPower(0.0);
                                _catapultState = CatapultState.CATAPULT_READY_TO_FIRE;
                                done[0] = true;
                            } else if (getRetractTicksMoved() >= MAX_FULL_RETRACT_TICKS) {
                                _retractMotor.setPower(0.0);
                                _catapultState = CatapultState.CATAPULT_READY_TO_FIRE;
                                _safetyStatus = "Retraction stopped at encoder limit";
                                done[0] = true;
                            } else if (retractTimer.milliseconds() >= MAX_RETRACT_TIME_MS) {
                                _retractMotor.setPower(0.0);
                                _catapultState = CatapultState.CATAPULT_NOT_READY;
                                _safetyStatus = "Retraction timed out; inspect mechanism";
                                done[0] = true;
                            }
                            break;
                        default:
                            _retractMotor.setPower(0.0);
                            _catapultState = CatapultState.CATAPULT_NOT_READY;
                            _safetyStatus = "Retraction stopped: unexpected state";
                            done[0] = true;
                            break;
                    }
                })
                .setDone(() -> done[0])
                .setEnd((endCondition) -> {
                    if (started[0]) {
                        _retractMotor.setPower(0.0);
                        if (endCondition != EndCondition.NATURALLY) {
                            _catapultState = CatapultState.CATAPULT_NOT_READY;
                            _safetyStatus = "Retraction interrupted; inspect mechanism";
                        }
                        started[0] = false;
                    }
                })
                .requiring(_catapultRequirement)
                .setConflictBehavior(ConflictBehavior.CANCEL);
    }

    public Command fireCatapult() {
        return fireCatapult(false);
    }
    public Command fireCatapult(boolean forceFire) {
        ElapsedTime timer = new ElapsedTime();
        boolean[] started = {false};
        boolean[] done = {false};

        return Command.build()
                .setStart(() -> {
                    started[0] = false;
                    done[0] = false;
                    if (!forceFire && !isCatapultReadyToFire()) {
                        _safetyStatus = "Fire rejected: catapult not ready";
                        done[0] = true;
                        return;
                    }
                    started[0] = true;
                    _safetyStatus = forceFire ? "Forced fire" : "OK";
                    _retractMotor.setPower(0.0);
                    _intakeMotor.setVelocity(0.0);
                    _blastOff.setPosition(CATAPULT_MOTOR_RELEASED_SERVO_POSITION);
                    _catapultState = CatapultState.CATAPULT_FIRING;
                    timer.reset();
                })
                .setExecute(() -> {
                    if (started[0] && timer.milliseconds() >= FIRE_LAUNCH_DELAY_MS) {
                        _catapultState = CatapultState.CATAPULT_FIRED;
                        done[0] = true;
                    }
                })
                .setDone(() -> done[0])
                .setEnd((endCondition) -> {
                    if (started[0]) {
                        _retractMotor.setPower(0.0);
                        if (endCondition != EndCondition.NATURALLY) {
                            _catapultState = CatapultState.CATAPULT_NOT_READY;
                            _safetyStatus = "Firing interrupted; inspect mechanism";
                        }
                        started[0] = false;
                    }
                })
                .requiring(_catapultRequirement)
                .setPriority(forceFire ? 1 : 0)
                .setConflictBehavior(ConflictBehavior.CANCEL);
    }

    // Instant command to turn intake on or off (respects catapult safety lock)
    private Command setIntake(boolean on, boolean reverse) {
        return Command.build()
                .setStart(() -> {
                    if (on && _catapultState == CatapultState.CATAPULT_READY_TO_FIRE) {
                        if (reverse) {
                            _intakeMotor.setVelocity(-INTAKE_MAX_VELOCITY_TICKS);
                        } else {
                            _intakeMotor.setVelocity(INTAKE_MAX_VELOCITY_TICKS);
                        }
                    } else {
                        _intakeMotor.setVelocity(0.0);
                    }
                })
                .setDone(() -> true);
    }

    public Command startIntake() {
        return setIntake(true, false);
    }
    public Command stopIntake() {
        return setIntake(false, false);
    }

    public Command reverseIntake() {
        return setIntake(true, true);
    }

//endregion

}
