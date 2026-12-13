package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.InitMenu;
import org.firstinspires.ftc.teamcode.Robot;

@Configurable
@Autonomous(name = "Back Shoot", preselectTeleOp = "Robot TeleOp")
public class BackShootAuto extends OpMode {
	// how long the shoot procedure runs (spin up + feed) before everything stops
	public static double shootTimeMs = 5000;
	// fixed wait before the shoot procedure, added on top of the InitMenu delay
	public static double shootStartDelayMs = 10000;

	// from the visualizer (degrees)
	private final PoseFactory poseFactory = PoseFactory.degrees();
	private final Pose startPose = poseFactory.of(62.75, 131.75, -90);
	private final Pose parkControl = poseFactory.of(58.75, 112.75, 0);
	private final Pose parkPose = poseFactory.of(14.75, 118.75, 0);

	private Robot robot;
	private InitMenu initMenu;


	@Override
	public void init() {
		robot = new Robot(this, false);
		robot.follower.setPose(startPose);
		initMenu = new InitMenu(this);
	}


	private Path park() {
		return curve(startPose, parkControl, parkPose).linear(startPose, parkPose);
	}


	@Override
	public void init_loop() {
		initMenu.update();
	}


	@Override
	public void start() {
		robot.setAlliance(initMenu.getAlliance());
		autoRoutine().schedule();
	}


	private Command autoRoutine() {
		return sequential(
				waitMs(initMenu.getDelaySeconds() * 1000 + shootStartDelayMs),
				// race ends when the timer does, which ends spin() and shoot() too
				race(
						robot.flywheel.spin(),
						robot.shoot(),
						waitMs(shootTimeMs)
				),
				robot.stopAll(),
				// follower holds the end pose after the path finishes
				follow(robot.follower, park())
		);
	}


	@Override
	public void loop() {
		robot.periodic();
	}


	@Override
	public void stop() {
		robot.stop();
	}
}
