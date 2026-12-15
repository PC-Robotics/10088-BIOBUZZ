package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.InitMenu;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// start from front
// shoot preload, intake garden, shoot on back, park audience side
// TODO - this sucks rn it gets stuck in the corner
// TODO - make variables configurable for panels
@Autonomous(name = "Cycle", preselectTeleOp = "Robot TeleOp")
public class CycleAuto extends OpMode {
	private final PoseFactory poseFactory = PoseFactory.degrees();
	private final Pose startPose = poseFactory.of(57.75, 8.75, 90);
	private final Pose gardenApproachEnd = poseFactory.of(24.75, 8.75, 180);
	private final Pose gardenApproachControl1 = poseFactory.of(42.75, 20.75, 0);
	// ram into the wall, maybe better to end path on time and ram for 1-2 sec??
	private final Pose gardenIntakeEnd = poseFactory.of(8.75 - 0.5, 8.75, 180);
	private final Pose backLineupStart = poseFactory.of(8.75 - 0.5, 8.75, 180);
	private final Pose backLineupEnd = poseFactory.of(60.75, 128.75, -100);
	private final Pose backLineupControl1 = poseFactory.of(30.75, 29.75, 0);
	private final Pose backLineupControl2 = poseFactory.of(0, 109.75, 0);
	private final Pose backLineupControl3 = poseFactory.of(54.75, 106.75, 0);
	private final Pose parkStart = poseFactory.of(60.75, 128.75, -90);
	private final Pose parkEnd = poseFactory.of(13.75, 90.75, 0);
	private final Pose parkControl1 = poseFactory.of(13.75, 72.75, 0);

	private Robot robot;
	private InitMenu initMenu;


	@Override
	public void init() {
		robot = new Robot(this, false);
		robot.follower.setPose(startPose);
		initMenu = new InitMenu(this);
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


	private Path gardenApproach() {
		return curve(startPose, gardenApproachControl1, gardenApproachEnd).linear(startPose, gardenApproachEnd);
	}


	private Path gardenIntake() {
		return line(gardenApproachEnd, gardenIntakeEnd).tangent()
				.with(Constants.foresightConfig.maxPathSpeed.at(0.25)); // drive slow into the garden
	}


	private Path backLineup() {
		return curve(backLineupStart, backLineupControl1, backLineupControl2, backLineupControl3, backLineupEnd)
				.linear(backLineupStart, backLineupEnd)
				.with(Constants.foresightConfig.maxPathSpeed.at(0.75)); // dont lose pollen while driving
	}


	private Path park() {
		return curve(parkStart, parkControl1, parkEnd).linear(parkStart, parkEnd);
	}


	private Command startRoutine() {
		return sequential(
				robot.intake.up(),
				robot.flywheel.spin()
		);
	}


	private Command autoRoutine() {
		return sequential(
				robot.shootFor(5000),
				robot.intake.down(),
				follow(robot.follower, gardenApproach()),
				robot.intake.intake(),
				race(
						follow(robot.follower, gardenIntake()),
						waitMs(3000)
				),
				// i think this is the problem
				instant(() -> robot.follower.hold(robot.follower.pose())),
				waitMs(2000), // keep intaking while stopped
				robot.intake.stop(),
				// transfer pulse
				robot.transfer.transfer(),
				waitMs(250),
				robot.transfer.stop(),
				robot.intake.intake(),
				follow(robot.follower, backLineup()),
				robot.intake.stop(),
				robot.shootFor(8000),
				robot.intake.up(),
				follow(robot.follower, park()),
				waitMs(1000),
				robot.stopRobot()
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
