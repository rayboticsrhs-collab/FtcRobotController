package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Super Good Auto Test", group = "Test")
public class SuperGoodAutoTest extends OpMode {
    private Command pathing;
    private Follower bot;
    GoodPaths paths;

    @Override
    public void init() {
        bot = Constants.create(hardwareMap);
        paths = new GoodPaths();

        pathing = follow(bot, paths.path1());
        bot.setPose(paths.start);
        Scheduler.reset();
    }

    @Override
    public void start() {
        Scheduler.schedule(pathing);
    }

    @Override
    public void loop() {
        Scheduler.execute();
        bot.update();
    }
}
