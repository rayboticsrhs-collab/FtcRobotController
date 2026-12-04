package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.groups.Groups.parallel;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
//import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoZephyr", group = "Autonomous")
public class AutoZephyr extends LinearOpMode {

    private Follower follower;

    // --- Mechanism Hardware (from greatTeleop) ---
    private DcMotorEx intakeMotor, retractMotor;
    private Servo blastOff;

    private Servo rampServo;
    private TouchSensor limitSwitch;

    // --- Mechanism Constants (from greatTeleop) ---
    private static final double INTAKE_MAX_VELOCITY_TICKS = 700.0;
    private static final double SERVO_ENGAGED = 0.05;
    private static final double SERVO_RELEASED = 0.2;
    private static final double FIRE_LAUNCH_DELAY = 0.4;
    private static final double CLUTCH_ENGAGE_DELAY = 0.20;
    private static final int MAX_FULL_RETRACT_TICKS = 1500;

    private static final double RAMP_RETRACTED = 0.0;
    private static final double RAMP_DEPLOYED = 0.69420;
    private static final double RAMP_MOVE_TIME_MS = 1000;

    // --- Flower Approach & Ramp Timing Constants ---
//    private static final double FLOWER_APPROACH_SPEED = 2.0;          // 2 in/s slow approach
//    private static final double FLOWER_APPROACH_SLOW_DISTANCE = 18.0;  // Final 6 in before each flower (3.0 s at 2 in/s)
    private static final double RAMP_DEPLOY_LEAD_SECONDS = 250;       // Ramp down 2.0 s before reaching flower
    private static final double RAMP_RETRACT_AFTER_LEAVE_MS = 500; // Ramp up 2.0 s after leaving flower

    private enum RetractState {
        IDLE,
        FIRING_WAIT,
        ENGAGING_CLUTCH,
        RUNNING_TO_SWITCH
    }

    private enum RampState {
        RAMP_UP,
        RAMP_DOWN
    }

    private RetractState retractState = RetractState.IDLE;
    private int retractStartTicks = 0;

    //region POSES
    private final PoseFactory poseFactory = PoseFactory.degrees();
    // units are in inches and degrees, values are relative to the start position
    private final Pose start = poseFactory.of(85.0861, 131.8125, 90);
    private final Pose firstShot = poseFactory.of(83.3173, 131.709, 90);

    private final Pose beforeFirstFlower = poseFactory.of(114.9093, 95.5228, 0);
    private final Pose advanceToBeforeFirstFlowerControlPoint1 = poseFactory.of(81.948, 104.898, 0);
    private final Pose advanceToBeforeFirstFlowerControlPoint2 = poseFactory.of(112.1061, 115.3746, 0);

    private final Pose firstFlower = poseFactory.of(125.8532, 95.2604, 0);

    private final Pose secondShot = poseFactory.of(81.1533, 10.9283, 267);
    private final Pose advanceToSecondShotControlPoint1 = poseFactory.of(90.5165, 97.4246, 0);
    private final Pose advanceToSecondShotControlPoint2 = poseFactory.of(141.5, 5.621, 0);
    private final Pose advanceToSecondShotControlPoint3 = poseFactory.of(84.8802, 44.6013, 0);

    private final Pose beforeSecondFlower = poseFactory.of(96.0877, 21.6096, 270);
    private final Pose advanceToBeforeSecondFlowerControlPoint1 = poseFactory.of(75.3109, 24.8527, 0);
    private final Pose advanceToBeforeSecondFlowerControlPoint2 =  poseFactory.of(92.5231, 47.7396, 0);

    private final Pose secondFlower = poseFactory.of(96.1542, 13.3454, 270);

    private final Pose thirdShot = secondShot;
    private final Pose advanceToThirdShotControlPoint1 = poseFactory.of(95.9129, 52.9595, 0);
    private final Pose advanceToThirdShotControlPoint2 = poseFactory.of(75.3442, 25.2431, 0);

    private final Pose park = poseFactory.of(126.7295, 21.6445, 270);
    private final Pose advanceToParkControlPoint1 = poseFactory.of(76.418, 31.5198, 0);

    //endregion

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
                        retractState = RetractState.IDLE;
                    } else {
                        retractMotor.setPower(0.0);
                        intakeMotor.setVelocity(0.0);
                        blastOff.setPosition(SERVO_ENGAGED);
                        timer.reset();
                        retractState = RetractState.ENGAGING_CLUTCH;
                    }
                })
                .setExecute(() -> {
                    if (retractState == RetractState.ENGAGING_CLUTCH) {
                        blastOff.setPosition(SERVO_ENGAGED);
                        if (timer.seconds() >= CLUTCH_ENGAGE_DELAY) {
                            retractStartTicks = retractMotor.getCurrentPosition();
                            retractState = RetractState.RUNNING_TO_SWITCH;
                        }
                    } else if (retractState == RetractState.RUNNING_TO_SWITCH) {
                        blastOff.setPosition(SERVO_ENGAGED);
                        int ticksMoved = Math.abs(retractMotor.getCurrentPosition() - retractStartTicks);
                        if (!limitSwitch.isPressed() || ticksMoved >= MAX_FULL_RETRACT_TICKS) {
                            retractMotor.setPower(0.0);
                            retractState = RetractState.IDLE;
                        } else {
                            retractMotor.setPower(1.0);
                        }
                    }
                })
                .setDone(() -> retractState == RetractState.IDLE || isStopRequested())
                .setEnd((endCondition) -> {
                    retractMotor.setPower(0.0);
                    blastOff.setPosition(SERVO_ENGAGED);
                    retractState = RetractState.IDLE;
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
                    retractState = RetractState.FIRING_WAIT;
                })
                .setExecute(() -> {
                    switch (retractState) {
                        case FIRING_WAIT:
                            retractMotor.setPower(0.0);
                            blastOff.setPosition(SERVO_RELEASED);
                            if (timer.seconds() >= FIRE_LAUNCH_DELAY) {
                                blastOff.setPosition(SERVO_ENGAGED);
                                timer.reset();
                                retractState = RetractState.ENGAGING_CLUTCH;
                            }
                            break;

                        case ENGAGING_CLUTCH:
                            retractMotor.setPower(0.0);
                            blastOff.setPosition(SERVO_ENGAGED);
                            if (timer.seconds() >= CLUTCH_ENGAGE_DELAY) {
                                retractStartTicks = retractMotor.getCurrentPosition();
                                if (!limitSwitch.isPressed()) {
                                    retractState = RetractState.IDLE; // Switch never released
                                } else {
                                    retractState = RetractState.RUNNING_TO_SWITCH;
                                }
                            }
                            break;

                        case RUNNING_TO_SWITCH:
                            blastOff.setPosition(SERVO_ENGAGED);
                            int ticksMoved = Math.abs(retractMotor.getCurrentPosition() - retractStartTicks);
                            if (!limitSwitch.isPressed() || ticksMoved >= MAX_FULL_RETRACT_TICKS) {
                                retractMotor.setPower(0.0);
                                retractState = RetractState.IDLE;
                            } else {
                                retractMotor.setPower(1.0);
                            }
                            break;

                        case IDLE:
                            break;
                    }
                })
                .setDone(() -> retractState == RetractState.IDLE)
                .setEnd((endCondition) -> {
                    retractMotor.setPower(0.0);
                    blastOff.setPosition(SERVO_ENGAGED);
                    retractState = RetractState.IDLE;
                });
    }

    // Instant command to turn intake on or off (respects catapult safety lock)
    public Command setIntake(boolean on) {
        return Command.build()
                .setStart(() -> {
                    if (on && retractState == RetractState.IDLE) {
                        intakeMotor.setVelocity(INTAKE_MAX_VELOCITY_TICKS);
                    } else {
                        intakeMotor.setVelocity(0.0);
                    }
                })
                .setDone(() -> true);
    }
//endregion

//region MAIN ROUTINE SEQUENCE

    /**
     * This routine is used to run the full autonomous sequence
     *
     * @return Command the command that will be executed.
     */
    public Command autoRoutine() {
        return sequential(
                retractCatapult(),
                waitMs(250),
                follow(follower, advanceToFirstShot()),
                waitMs(500),
                fireForward(),
                waitMs(50),
                parallel(
                        follow(follower, advanceToBeforeFirstFlower()),
                        sequential(
                                waitMs(RAMP_DEPLOY_LEAD_SECONDS),
//                                Commands.waitUntil(() -> isTwoSecondsBeforeFlower(intakeFlower1)),
                                deployRamp()
                        )
                ),
                setIntake(true),
                follow(follower, advanceToFirstFlower()),
                waitMs(4000),
                parallel(
                        follow(follower, advanceToSecondShot()),
                        setIntake(false),
                        sequential(
                                waitMs(RAMP_RETRACT_AFTER_LEAVE_MS),
                                retractRamp()
                        )
                ),
                waitMs(500),
                fireForward(),
                waitMs(50),

                setIntake(true),
                parallel(
                        follow(follower, advanceToBeforeSecondFlower()),
                        sequential(
                                waitMs(RAMP_DEPLOY_LEAD_SECONDS),
//                                Commands.waitUntil(() -> isTwoSecondsBeforeFlower(intakeFlower2)),
                                deployRamp()
                        )
                ),
                follow(follower, advanceToSecondFlower()),
                waitMs(4000),
                parallel(
                        follow(follower, advanceToThirdShot()),
                        setIntake(false),
                        sequential(
                                waitMs(RAMP_RETRACT_AFTER_LEAVE_MS),
                                retractRamp()
                        )
                ),
                waitMs(500),
                fireForward(),
                waitMs(50),

                follow(follower, advanceToPark()));
    }

    //endregion
    //region runOpMode()
    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // --- Initialize Non-Drive Hardware (from greatTeleop) ---
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        retractMotor = hardwareMap.get(DcMotorEx.class, "retractMotor");
        blastOff = hardwareMap.get(Servo.class, "blastOff");
        rampServo = hardwareMap.get(Servo.class, "rampServo");
        limitSwitch = hardwareMap.get(TouchSensor.class, "limitSwitch");

        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        retractMotor.setDirection(DcMotor.Direction.REVERSE);

        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        retractMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        retractMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        retractMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        blastOff.setPosition(SERVO_ENGAGED);
        rampServo.setPosition(RAMP_RETRACTED);


        telemetry.addData("NC Limit Switch", limitSwitch.isPressed() ? "AT REST / UP (true)" : "TRIPPED / DOWN (false)");
        telemetry.update();

        waitForStart();
        schedule(autoRoutine());

        try {
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();

                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("heading", follower.pose().heading());
                telemetry.addData("Catapult State", retractState);
                telemetry.addData("NC Limit Switch", limitSwitch.isPressed() ? "AT REST / UP (true)" : "TRIPPED / DOWN (false)");

                if (follower.currentPath() != null) {
                    telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path number", follower.pathIndex());
                }

                telemetry.update();
            }
        } finally {
            // Runs immediately when Stop is pressed or the 30s Auto timer expires
            Scheduler.reset();
            retractMotor.setPower(0.0);
            intakeMotor.setVelocity(0.0);
            blastOff.setPosition(SERVO_ENGAGED);
            retractState = RetractState.IDLE;
        }

    }
//endregion
//region MOVEMENT PATHS
    public Path advanceToFirstShot() {
        return Paths.line(
                        start,
                        firstShot)
                .constant(firstShot);
    }

    public Path advanceToBeforeFirstFlower() {
        return Paths.curve(
                        firstShot,
                        advanceToBeforeFirstFlowerControlPoint1,
                        advanceToBeforeFirstFlowerControlPoint2,
                        beforeFirstFlower)
                .linear(firstShot, beforeFirstFlower);
    }

    public Path advanceToFirstFlower() {
        return Paths.line(beforeFirstFlower,
                        firstFlower)
                .constant(firstFlower);
    }

    public Path advanceToSecondShot() {
        return Paths.curve(firstFlower,
                        advanceToSecondShotControlPoint1,
                        advanceToSecondShotControlPoint2,
                        advanceToSecondShotControlPoint3,
                        secondShot)
                .linear(firstFlower, secondShot);
    }

    public Path advanceToBeforeSecondFlower() {
        return Paths.curve(
                        secondShot,
                        advanceToBeforeSecondFlowerControlPoint1,
                        advanceToBeforeSecondFlowerControlPoint2,
                        beforeSecondFlower)
                .linear(secondShot,
                        beforeSecondFlower);
    }

    public Path advanceToSecondFlower() {
        return Paths.line(
                        beforeSecondFlower,
                        secondFlower)
                .linear(beforeSecondFlower,
                        secondFlower);

    }

    public Path advanceToThirdShot() {
        return Paths.curve(
                        secondFlower,
                        advanceToThirdShotControlPoint1,
                        advanceToThirdShotControlPoint2,
                        thirdShot)
                .linear(secondFlower, thirdShot);
    }

    public Path advanceToPark() {
        return Paths.curve(
                        thirdShot,
                        advanceToParkControlPoint1,
                        park)
                .linear(thirdShot, park);
    }
    //endregion
}