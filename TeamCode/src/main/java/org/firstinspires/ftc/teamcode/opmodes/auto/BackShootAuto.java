package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.commands.Commands.waitMs;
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


// waits for tm8, shoots from the back, then parks back side
// TODO - make start wait time reliant on InitMenu
@Configurable
@Autonomous(name = "Back Shoot", preselectTeleOp = "Robot TeleOp")
public class BackShootAuto extends OpMode {
	public static int shootTimeMs = 5000;


	// poses
	private final PoseFactory poseFactory = PoseFactory.degrees();
	private final Pose startPose = poseFactory.of(62.75, 131.75, -90);
	private final Pose parkControlPose = poseFactory.of(58.75, 112.75, 0);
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
		return curve(startPose, parkControlPose, parkPose).linear(startPose, parkPose);
	}


	@Override
	public void init_loop() {
		initMenu.update();
	}


	@Override
	public void start() {
		robot.setAlliance(initMenu.getAlliance());
		sequential(
				startRoutine(),
				waitMs(initMenu.getDelaySeconds() * 1000),
				autoRoutine()
		).schedule();
	}


	private Command startRoutine() {
		return sequential(
				robot.intake.up()
		);
	}


	private Command autoRoutine() {
		return sequential(
				robot.shootFor(shootTimeMs),
				robot.stopRobot(),
				follow(robot.follower, park()) // HUSTLEEEE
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
