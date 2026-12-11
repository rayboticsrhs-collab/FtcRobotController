package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PedroPathFile;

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

    // Paths come from the visualizer save file; see PedroPathFile for how to update them.
    public static final String PATH_FILE = "AutoSeraph.pp.json";
    /** Every path name autoRoutine() uses; checked at init and by AutoSeraphPathFileTest. */
    public static final String[] PATH_NAMES = {
            "advanceToFirstShot", "advanceToBeforeFirstFlower", "advanceToFirstFlower",
            "advanceToSecondShot", "advanceToBeforeSecondFlower", "advanceToSecondFlower",
            "advanceToThirdShot", "advanceToPark"};
    private PedroPathFile paths;

    public Command autoRoutine() {
        return sequential(
                robot.retractCatapult(),
                waitMs(250),
                follow(follower, paths.get("advanceToFirstShot")),
                waitMs(500),
                robot.fireAndReloadCatapult(),
                waitMs(50),
                parallel(
                        follow(follower, paths.get("advanceToBeforeFirstFlower")),
                        sequential(waitMs(RAMP_DEPLOY_LEAD_MS), robot.deployRamp())
                ),
                robot.startIntake(),
                follow(follower, paths.get("advanceToFirstFlower")),
                waitMs(4000),
                parallel(
                        follow(follower, paths.get("advanceToSecondShot")),
                        robot.stopIntake(),
                        sequential(waitMs(RAMP_RETRACT_AFTER_LEAVE_MS), robot.retractRamp())
                ),
                waitMs(500),
                robot.fireAndReloadCatapult(),
                waitMs(50),
                robot.startIntake(),
                parallel(
                        follow(follower, paths.get("advanceToBeforeSecondFlower")),
                        sequential(waitMs(RAMP_DEPLOY_LEAD_MS), robot.deployRamp())
                ),
                follow(follower, paths.get("advanceToSecondFlower")),
                waitMs(4000),
                parallel(
                        follow(follower, paths.get("advanceToThirdShot")),
                        robot.stopIntake(),
                        sequential(waitMs(RAMP_RETRACT_AFTER_LEAVE_MS), robot.retractRamp())
                ),
                waitMs(500),
                robot.fireAndReloadCatapult(),
                waitMs(50),
                follow(follower, paths.get("advanceToPark"))
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        robot.initMechanisms(hardwareMap, "intakeMotor", "retractMotor", "blastOff", "rampServo", "limitSwitch");
        paths = PedroPathFile.load(hardwareMap.appContext, PATH_FILE);
        paths.require(PATH_NAMES);
        follower = Constants.create(hardwareMap);
        follower.setPose(paths.getStartPose());
        follower.update();

        telemetry.addData("Paths", "%d loaded from %s", paths.getNames().size(), paths.getSource());
        telemetry.addData("Start pose", "x=%.1f y=%.1f heading=%.0f°",
                paths.getStartPose().x(), paths.getStartPose().y(), Math.toDegrees(paths.getStartPose().heading()));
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
}
