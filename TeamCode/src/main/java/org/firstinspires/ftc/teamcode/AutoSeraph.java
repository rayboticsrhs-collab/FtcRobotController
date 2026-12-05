package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "AutoSeraph", group = "Autonomous")
public class AutoSeraph extends LinearOpMode {
    private static final double RAMP_DEPLOY_LEAD_MS = 250;
    private static final double RAMP_RETRACT_AFTER_LEAVE_MS = 500;

    private final RaybotRatchet robot = new RaybotRatchet();
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();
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
    private final Pose advanceToBeforeSecondFlowerControlPoint2 = poseFactory.of(92.5231, 47.7396, 0);
    private final Pose secondFlower = poseFactory.of(96.1542, 13.3454, 270);

    private final Pose thirdShot = secondShot;
    private final Pose advanceToThirdShotControlPoint1 = poseFactory.of(95.9129, 52.9595, 0);
    private final Pose advanceToThirdShotControlPoint2 = poseFactory.of(75.3442, 25.2431, 0);
    private final Pose park = poseFactory.of(126.7295, 21.6445, 270);
    private final Pose advanceToParkControlPoint1 = poseFactory.of(76.418, 31.5198, 0);

    public Command autoRoutine() {
        return sequential(
                robot.retractCatapult(),
                waitMs(250),
                follow(follower, advanceToFirstShot()),
                waitMs(500),
                robot.fireAndReloadCatapult(),
                waitMs(50),
                parallel(
                        follow(follower, advanceToBeforeFirstFlower()),
                        sequential(waitMs(RAMP_DEPLOY_LEAD_MS), robot.deployRamp())
                ),
                robot.startIntake(),
                follow(follower, advanceToFirstFlower()),
                waitMs(4000),
                parallel(
                        follow(follower, advanceToSecondShot()),
                        robot.stopIntake(),
                        sequential(waitMs(RAMP_RETRACT_AFTER_LEAVE_MS), robot.retractRamp())
                ),
                waitMs(500),
                robot.fireAndReloadCatapult(),
                waitMs(50),
                robot.startIntake(),
                parallel(
                        follow(follower, advanceToBeforeSecondFlower()),
                        sequential(waitMs(RAMP_DEPLOY_LEAD_MS), robot.deployRamp())
                ),
                follow(follower, advanceToSecondFlower()),
                waitMs(4000),
                parallel(
                        follow(follower, advanceToThirdShot()),
                        robot.stopIntake(),
                        sequential(waitMs(RAMP_RETRACT_AFTER_LEAVE_MS), robot.retractRamp())
                ),
                waitMs(500),
                robot.fireAndReloadCatapult(),
                waitMs(50),
                follow(follower, advanceToPark())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        robot.initMechanisms(hardwareMap, "intakeMotor", "retractMotor", "blastOff", "rampServo", "limitSwitch");
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.addData("NC Limit Switch", robot.isLimitSwitchPressed() ? "TRIPPED / DOWN (false)" : "AT REST / UP (true)");
        telemetry.update();

        try {
            waitForStart();
            if (isStopRequested()) {
                return;
            }
            robot.start();
            schedule(autoRoutine());
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();

                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("heading", follower.pose().heading());
                telemetry.addData("Catapult State", robot.getCatapultState());
                telemetry.addData("Ratchet Safety Status", robot.getSafetyStatus());
                telemetry.addData("NC Limit Switch", robot.isLimitSwitchPressed() ? "TRIPPED / DOWN (false)" : "AT REST / UP (true)");
                if (follower.currentPath() != null) {
                    telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path number", follower.pathIndex());
                }
                telemetry.update();
            }
        } finally {
            robot.stopCatapult();
            Scheduler.reset();
        }
    }

    public Path advanceToFirstShot() {
        return Paths.line(start, firstShot).constant(firstShot);
    }

    public Path advanceToBeforeFirstFlower() {
        return Paths.curve(firstShot, advanceToBeforeFirstFlowerControlPoint1,
                advanceToBeforeFirstFlowerControlPoint2, beforeFirstFlower)
                .linear(firstShot, beforeFirstFlower);
    }

    public Path advanceToFirstFlower() {
        return Paths.line(beforeFirstFlower, firstFlower).constant(firstFlower);
    }

    public Path advanceToSecondShot() {
        return Paths.curve(firstFlower, advanceToSecondShotControlPoint1,
                advanceToSecondShotControlPoint2, advanceToSecondShotControlPoint3, secondShot)
                .linear(firstFlower, secondShot);
    }

    public Path advanceToBeforeSecondFlower() {
        return Paths.curve(secondShot, advanceToBeforeSecondFlowerControlPoint1,
                advanceToBeforeSecondFlowerControlPoint2, beforeSecondFlower)
                .linear(secondShot, beforeSecondFlower);
    }

    public Path advanceToSecondFlower() {
        return Paths.line(beforeSecondFlower, secondFlower).linear(beforeSecondFlower, secondFlower);
    }

    public Path advanceToThirdShot() {
        return Paths.curve(secondFlower, advanceToThirdShotControlPoint1,
                advanceToThirdShotControlPoint2, thirdShot).linear(secondFlower, thirdShot);
    }

    public Path advanceToPark() {
        return Paths.curve(thirdShot, advanceToParkControlPoint1, park).linear(thirdShot, park);
    }
}
