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

import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoSeraph", group = "Autonomous")
public class AutoSeraph extends LinearOpMode {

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
    private static final int MAX_FULL_RETRACT_TICKS = 1175;

    private static final double RAMP_RETRACTED = 0.69420;
    private static final double RAMP_DEPLOYED = 0.0;
    private static final double RAMP_MOVE_TIME = 0.4;

    private enum RetractState {
        IDLE,
        FIRING_WAIT,
        ENGAGING_CLUTCH,
        RUNNING_TO_SWITCH
    }

    private RetractState retractState = RetractState.IDLE;
    private int retractStartTicks = 0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56.1965, 9.1792, 270);
    private final Pose fromStartTo1Shoot = poseFactory.of(58.9938, 9.2959, 270);
    private final Pose intakeFlower1 = poseFactory.of(17.799, 43.7435, 180);
    private final Pose intakeFlower1Control1 = poseFactory.of(34.5486, 22.4769, 0);
    private final Pose intakeFlower1Control2 = poseFactory.of(38.2105, 46.232, 0);
    private final Pose intakeFlower1Segment1Start = poseFactory.of(17.799, 43.7435, 270);
    private final Pose intakeFlower1Segment1End = poseFactory.of(17.799, 43.7435, 180);
    private final Pose intakeFlower1Segment2Start = poseFactory.of(17.799, 43.7435, 180);
    private final Pose intakeFlower1Segment2End = poseFactory.of(17.799, 43.7435, 180);
    private final Pose shoot2 = poseFactory.of(60.5253, 131.1525, 87);
    private final Pose shoot2Control1 = poseFactory.of(43.5407, 56.1134, 0);
    private final Pose shoot2Control2 = poseFactory.of(0, 84.5109, 0);
    private final Pose shoot2Control3 = poseFactory.of(29.1258, 98.236, 0);
    private final Pose shoot2Control4 = poseFactory.of(30.9049, 123.9994, 0);
    private final Pose shoot2Control5 = poseFactory.of(58.3427, 103.9679, 0);
    private final Pose shoot2Segment1Start = poseFactory.of(60.5253, 131.1525, 180);
    private final Pose shoot2Segment1End = poseFactory.of(60.5253, 131.1525, 87);
    private final Pose shoot2Segment2Heading = poseFactory.of(60.5253, 131.1525, 87);
    private final Pose intakeFlower2Start = poseFactory.of(60.5253, 131.1525, 87);
    private final Pose intakeFlower2 = poseFactory.of(44.7275, 122.3207, 90);
    private final Pose intakeFlower2Control1 = poseFactory.of(46.2759, 100.3731, 0);
    private final Pose shoot3Start = poseFactory.of(44.7275, 122.3207, 90);
    private final Pose shoot3 = poseFactory.of(59.7944, 131.6198, 87);
    private final Pose shoot3Control1 = poseFactory.of(60.5409, 104.2162, 0);
    private final Pose parkStart = poseFactory.of(59.7944, 131.6198, 87);
    private final Pose park = poseFactory.of(14.571, 120.1837, 270);
    private final Pose parkControl1 = poseFactory.of(59.8067, 104.8862, 0);
    private final Pose parkControl2 = poseFactory.of(36.9915, 121.2805, 0);

    public Command setRamp(double targetPosition) {
        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    rampServo.setPosition(targetPosition);
                })
                .setDone(() -> timer.seconds() >= RAMP_MOVE_TIME || isStopRequested());
    }

    public Command retractRamp() {
        return setRamp(RAMP_RETRACTED);
    }

    public Command deployRamp() {
        ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    rampServo.setPosition(RAMP_DEPLOYED);
                })
                .setDone(() -> timer.seconds() >= 0.4 || isStopRequested());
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

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                retractCatapult(),
                follow(follower, fromStartTo1Shoot()),
                waitMs(1000),
                fireForward(),
                waitMs(1000),

                setIntake(true),
                parallel(
                        follow(follower, intakeFlower1()),
                        sequential(
                                waitMs(50),
                                Commands.waitUntil(() ->
                                        follower.currentPath() != null &&
                                                follower.distanceToEndpoint() <= 28.0
                                ),
                                deployRamp()
                        )
                ),
                waitMs(4000),
                setIntake(false),
                retractRamp(),
                follow(follower, shoot2()),
                waitMs(1000),
                fireForward(),
                waitMs(1000),

                setIntake(true),
                parallel(
                        follow(follower, intakeFlower2()),
                        sequential(
                                waitMs(50),
                                Commands.waitUntil(() ->
                                        follower.currentPath() != null &&
                                                follower.distanceToEndpoint() <= 16.0
                                ),
                                deployRamp()
                        )
                ),
                waitMs(4000),
                setIntake(false),
                retractRamp(),
                follow(follower, shoot3()),
                waitMs(1000),
                fireForward(),
                waitMs(1000),

                follow(follower, park()),
                waitMs(2000)
        );
    }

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

    public Path fromStartTo1Shoot() {
        return Paths.line(start, fromStartTo1Shoot).constant(fromStartTo1Shoot);
    }

    public Path intakeFlower1() {
        return Paths.curve(fromStartTo1Shoot, intakeFlower1Control1, intakeFlower1Control2, intakeFlower1).heading(Interpolator.piecewise().until(0.8, Interpolator.linear(intakeFlower1Segment1Start, intakeFlower1Segment1End)).until(1, Interpolator.linear(intakeFlower1Segment2Start, intakeFlower1Segment2End)));
    }

    public Path shoot2() {
        return Paths.curve(intakeFlower1, shoot2Control1, shoot2Control2, shoot2Control3, shoot2Control4, shoot2Control5, shoot2).heading(Interpolator.piecewise().until(0.9, Interpolator.linear(shoot2Segment1Start, shoot2Segment1End)).until(1, Interpolator.constant(shoot2Segment2Heading)));
    }

    public Path intakeFlower2() {
        return Paths.curve(shoot2, intakeFlower2Control1, intakeFlower2).constant(intakeFlower2);
    }

    public Path shoot3() {
        return Paths.curve(shoot3Start, shoot3Control1, shoot3).linear(shoot3Start, shoot3);
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, parkControl2, park).linear(parkStart, park);
    }
}