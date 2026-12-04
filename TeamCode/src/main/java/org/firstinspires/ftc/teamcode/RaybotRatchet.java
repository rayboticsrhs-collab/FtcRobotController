package org.firstinspires.ftc.teamcode;


import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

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
    static final double RAMP_UP_POSITION = 0;
    static final double RAMP_DOWN_POSITION = 0.69420;

    // --- Timing Constants (seconds) ---
    static final double FIRE_LAUNCH_DELAY_MS = 400;          // Time servo stays at 0.2 so clutch releases & arm launches clear of switch
    static final double CLUTCH_ENGAGE_DELAY_MS = 200;         // Time motor waits after servo commands 0.05 so clutch locks before spinning

    // --- Failsafe Encoder Limit ---
    static final int MAX_FULL_RETRACT_TICKS = 1500;         // Failsafe: Max ticks allowed during full pull-down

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

    private String _safetyStatus;

    ElapsedTime _driveDeltaLoopTimer = new ElapsedTime();
    ElapsedTime _catapultMotorClutchEngageVerificationTimer = new ElapsedTime();

    // keep track of joystick values to ramp accel/decel
    double currentY = 0.0;
    double currentX = 0.0;
    double currentRX = 0.0;

    public enum CatapultState {
        //catapult states
        CATAPULT_NOT_READY,
        CATAPULT_SERVO_DISENGAGING,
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
        RAMP_MOVING_UP,
        RAMP_MOVING_DOWN,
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
        _intakeMotor = hardwareMap.get(DcMotorEx.class, intakeMotorName);
        _retractMotor = hardwareMap.get(DcMotorEx.class, retractMotorName);
        _blastOff = hardwareMap.get(Servo.class, blastOffName);
        _rampServo = hardwareMap.get(Servo.class, rampServoName);
        _limitSwitch = hardwareMap.get(TouchSensor.class, limitSwitchName);

        // --- 2) Motor directions ---
        _frontLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        _backLeftDrive.setDirection(DcMotor.Direction.FORWARD);
        _frontRightDrive.setDirection(DcMotor.Direction.REVERSE);
        _backRightDrive.setDirection(DcMotor.Direction.REVERSE);
        _intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        _retractMotor.setDirection(DcMotor.Direction.REVERSE);

        // --- 3) Run modes & zero power behavior ---
        _frontLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        _frontRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        _backLeftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        _backRightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        _intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        _retractMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        _frontLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        _frontRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        _backLeftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        _backRightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        _intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        _retractMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        _frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        _frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        _backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        _backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this._movementState = MovementState.MY_RATCHET_IS_NOT_MOVING;

        _intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this._intakeState = IntakeState.INTAKE_STOPPED;
        this._previousIntakeState = _intakeState;


        _retractMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        _blastOff.setPosition(CATAPULT_MOTOR_ENGAGED_SERVO_POSITION);
        this._catapultState = CatapultState.CATAPULT_NOT_READY;

        _rampServo.setPosition(RAMP_UP_POSITION);
        this._rampState = RampState.RAMP_UP;

        _driveDeltaLoopTimer.reset();
        _catapultMotorClutchEngageVerificationTimer.reset();
    }

    public void start() {
        _driveDeltaLoopTimer.reset();
        _catapultMotorClutchEngageVerificationTimer.reset();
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

    /**
     * Returns true if the limit switch is pressed
     *
     * @return boolean true if the limit switch is pressed
     */
    public boolean isLimitSwitchPressed() {
        return !_limitSwitch.isPressed(); // false = pressed
    }

    /**
     * Returns true if the catapult is not ready to fire
     *
     * @return boolean true if the catapult is not ready to fire
     */
    public boolean isCatapultUpOrRetracting() {
        return _catapultState != CatapultState.CATAPULT_NOT_READY;
    }

    public double getRetractTicksMoved() {
        return _retractMotor.getCurrentPosition() - retractStartTicks;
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
     * Fires the catapult, does not reload it.
     */
    public void fireCatapult() {
        if (_catapultState == CatapultState.CATAPULT_NOT_READY) {
            return;
        }
        _retractMotor.setPower(0.0);
        _blastOff.setPosition(CATAPULT_MOTOR_RELEASED_SERVO_POSITION);
        _catapultState = CatapultState.CATAPULT_FIRING;
        if (_catapultMotorClutchEngageVerificationTimer.milliseconds() >= FIRE_LAUNCH_DELAY_MS) {
            _catapultMotorClutchEngageVerificationTimer.reset();
            _catapultState = CatapultState.CATAPULT_FIRED;
        }
    }

    /**
     * Fires the catapult only if it is ready to fire and then attempts to reload it.
     */
    public void fireAndReloadCatapult() {
        if (_catapultState == CatapultState.CATAPULT_NOT_READY) {
            return;
        }
        fireCatapult();
        reloadCatapult();

    }

    /**
     * Reloads the catapult only if it can be reloaded,
     * if it is already loaded it does nothing.
     */
    public void reloadCatapult() {
        switch (_catapultState) {
            case CATAPULT_NOT_READY:
                // get it ready
                _retractMotor.setPower(0.0);
                _blastOff.setPosition(CATAPULT_MOTOR_ENGAGED_SERVO_POSITION);
                if (_catapultMotorClutchEngageVerificationTimer.seconds() >= CLUTCH_ENGAGE_DELAY_MS) {
                    retractStartTicks = _retractMotor.getCurrentPosition();

                    if (isLimitSwitchPressed()) {
                        // Switch is STILL pressed at the bottom (catapult didn't leave the switch!)
                        _safetyStatus = "WARN: Switch stayed tripped (did clutch release?)";
                        _catapultState = CatapultState.CATAPULT_READY_TO_FIRE;
                    } else {
                        _safetyStatus = "RETRACTING...";
                        _catapultState = CatapultState.CATAPULT_LOADING_TO_FIRE;
                    }
                }
                break;
            case CATAPULT_SERVO_ENGAGING:
                if (_blastOff.getPosition() == CATAPULT_MOTOR_ENGAGED_SERVO_POSITION) {
                    _safetyStatus = "BLAST OFF SERVO ENGAGED";
                    _catapultState = CatapultState.CATAPULT_SERVO_ENGAGED;
                    _catapultMotorClutchEngageVerificationTimer.reset();
                }

                break;
            case CATAPULT_SERVO_ENGAGED:
                //wait for a hot second to ensure that we can retract
                if (!(_catapultMotorClutchEngageVerificationTimer.milliseconds() >= CLUTCH_ENGAGE_DELAY_MS)) {
                    break;
                }
                // we can load the catapult
                retractStartTicks = 0;
                _retractMotor.setPower(1.0);
                _catapultState = CatapultState.CATAPULT_LOADING_TO_FIRE;
                _catapultMotorClutchEngageVerificationTimer.reset();
                break;
            case CATAPULT_LOADING_TO_FIRE:
                int ticksMoved = Math.abs(_retractMotor.getCurrentPosition() - retractStartTicks);
                if (isLimitSwitchPressed() || ticksMoved >= MAX_FULL_RETRACT_TICKS) {
                    _retractMotor.setPower(0.0);
                    _catapultState = CatapultState.CATAPULT_READY_TO_FIRE;
                } else {
                    _retractMotor.setPower(1.0);
                    _catapultState = CatapultState.CATAPULT_LOADING_TO_FIRE;
                }
                break;
            case CATAPULT_SERVO_DISENGAGING:
            case CATAPULT_FIRED:
            case CATAPULT_FIRING:
            case CATAPULT_READY_TO_FIRE:
            default:
                break;
        }


    }

    public void startIntake() {
        _intakeMotor.setVelocity(INTAKE_MAX_VELOCITY_TICKS);
        _intakeState = IntakeState.INTAKE_RUNNING;
    }

    public void stopIntake() {
        _intakeMotor.setVelocity(0.0);
        _intakeState = IntakeState.INTAKE_STOPPED;
    }

    public void reverseIntake() {
        _intakeMotor.setVelocity(-INTAKE_MAX_VELOCITY_TICKS);
    }

    public void moveRampUp() {
        if (_rampState == RampState.RAMP_UP) {
            return;
        }
        _rampServo.setPosition(RAMP_UP_POSITION);
        _rampState = RampState.RAMP_MOVING_UP;
        if (_rampServo.getPosition() == RAMP_UP_POSITION) {
            _rampState = RampState.RAMP_UP;
        }
    }

    public void MoveRampDown() {
        if (_rampState == RampState.RAMP_DOWN) {
            return;
        }
        _rampServo.setPosition(RAMP_DOWN_POSITION);
        _rampState = RampState.RAMP_MOVING_DOWN;

        if (_rampServo.getPosition() == RAMP_DOWN_POSITION) {
            _rampState = RampState.RAMP_DOWN;
        }
    }

    //region ROBOT ACTIONS
    public Command setRamp(double targetPosition) {
        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    rampServo.setPosition(targetPosition);
                })
                .setDone(() -> timer.milliseconds() >= RAMP_MOVE_TIME_MS || isStopRequested());
    }

    public Command retractRamp() {
        return setRamp(RAMP_RETRACTED);
    }

    public Command deployRamp() {
        return setRamp(RAMP_DEPLOYED);
    }

    public Command retractCatapult() {
        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> {
                    if (!limitSwitch.isPressed()) {
                        // Already down on the switch; finish immediately
                        retractState = AutoZephyr.RetractState.IDLE;
                    } else {
                        retractMotor.setPower(0.0);
                        intakeMotor.setVelocity(0.0);
                        blastOff.setPosition(SERVO_ENGAGED);
                        timer.reset();
                        retractState = AutoZephyr.RetractState.ENGAGING_CLUTCH;
                    }
                })
                .setExecute(() -> {
                    if (retractState == AutoZephyr.RetractState.ENGAGING_CLUTCH) {
                        blastOff.setPosition(SERVO_ENGAGED);
                        if (timer.seconds() >= CLUTCH_ENGAGE_DELAY) {
                            retractStartTicks = retractMotor.getCurrentPosition();
                            retractState = AutoZephyr.RetractState.RUNNING_TO_SWITCH;
                        }
                    } else if (retractState == AutoZephyr.RetractState.RUNNING_TO_SWITCH) {
                        blastOff.setPosition(SERVO_ENGAGED);
                        int ticksMoved = Math.abs(retractMotor.getCurrentPosition() - retractStartTicks);
                        if (!limitSwitch.isPressed() || ticksMoved >= MAX_FULL_RETRACT_TICKS) {
                            retractMotor.setPower(0.0);
                            retractState = AutoZephyr.RetractState.IDLE;
                        } else {
                            retractMotor.setPower(1.0);
                        }
                    }
                })
                .setDone(() -> retractState == AutoZephyr.RetractState.IDLE || isStopRequested())
                .setEnd((endCondition) -> {
                    retractMotor.setPower(0.0);
                    blastOff.setPosition(SERVO_ENGAGED);
                    retractState = AutoZephyr.RetractState.IDLE;
                });
    }

    // Fires catapult, engages clutch, and pulls down to NC limit switch with 1700-tick failsafe
    public Command fireForward() {
        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> {
                    retractMotor.setPower(0.0);
                    intakeMotor.setVelocity(0.0); // Safety interlock from TeleOp
                    blastOff.setPosition(SERVO_RELEASED);
                    timer.reset();
                    retractState = AutoZephyr.RetractState.FIRING_WAIT;
                })
                .setExecute(() -> {
                    switch (retractState) {
                        case FIRING_WAIT:
                            retractMotor.setPower(0.0);
                            blastOff.setPosition(SERVO_RELEASED);
                            if (timer.seconds() >= FIRE_LAUNCH_DELAY) {
                                blastOff.setPosition(SERVO_ENGAGED);
                                timer.reset();
                                retractState = AutoZephyr.RetractState.ENGAGING_CLUTCH;
                            }
                            break;

                        case ENGAGING_CLUTCH:
                            retractMotor.setPower(0.0);
                            blastOff.setPosition(SERVO_ENGAGED);
                            if (timer.seconds() >= CLUTCH_ENGAGE_DELAY) {
                                retractStartTicks = retractMotor.getCurrentPosition();
                                if (!limitSwitch.isPressed()) {
                                    retractState = AutoZephyr.RetractState.IDLE; // Switch never released
                                } else {
                                    retractState = AutoZephyr.RetractState.RUNNING_TO_SWITCH;
                                }
                            }
                            break;

                        case RUNNING_TO_SWITCH:
                            blastOff.setPosition(SERVO_ENGAGED);
                            int ticksMoved = Math.abs(retractMotor.getCurrentPosition() - retractStartTicks);
                            if (!limitSwitch.isPressed() || ticksMoved >= MAX_FULL_RETRACT_TICKS) {
                                retractMotor.setPower(0.0);
                                retractState = AutoZephyr.RetractState.IDLE;
                            } else {
                                retractMotor.setPower(1.0);
                            }
                            break;

                        case IDLE:
                            break;
                    }
                })
                .setDone(() -> retractState == AutoZephyr.RetractState.IDLE)
                .setEnd((endCondition) -> {
                    retractMotor.setPower(0.0);
                    blastOff.setPosition(SERVO_ENGAGED);
                    retractState = AutoZephyr.RetractState.IDLE;
                });
    }

    // Instant command to turn intake on or off (respects catapult safety lock)
    public Command setIntake(boolean on) {
        return Command.build()
                .setStart(() -> {
                    if (on && retractState == AutoZephyr.RetractState.IDLE) {
                        intakeMotor.setVelocity(INTAKE_MAX_VELOCITY_TICKS);
                    } else {
                        intakeMotor.setVelocity(0.0);
                    }
                })
                .setDone(() -> true);
    }
//endregion

}
