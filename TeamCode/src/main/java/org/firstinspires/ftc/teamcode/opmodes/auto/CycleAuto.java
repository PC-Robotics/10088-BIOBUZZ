package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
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
import org.firstinspires.ftc.teamcode.pedro.Constants;

// shoot preload, drive to and intake a ball at 25% speed, drive to the far side, shoot, park
@Configurable
@Autonomous(name = "Cycle", preselectTeleOp = "Robot TeleOp")
public class CycleAuto extends OpMode {
	// spin up + feed time for each shoot
	public static double firstShootTimeMs = 5000;
	public static double secondShootTimeMs = 8000;
	public static double intakePathSpeed = 0.25; // fraction of max speed on path 2
	public static double path2TimeoutMs = 3000; // give up on path 2 if it gets stuck
	public static double path3Speed = 0.75; // fraction of max speed on path 3
	public static double intakePower = 1.0;
	public static double transferPulsePower = 1.0;
	public static double transferPulseMs = 250;
	public static double intakeHoldMs = 2000; // intake only (no transfer) after path 2

	// from the visualizer (degrees)
	private final PoseFactory poseFactory = PoseFactory.degrees();
	private final Pose startPose = poseFactory.of(57.75, 8.75, 90);
	private final Pose path1End = poseFactory.of(24.75, 8.75, 180);
	private final Pose path1Control1 = poseFactory.of(42.75, 20.75, 0);
	// 0.5" further left than the visualizer's 8.75; path 3 starts where path 2 ends
	private final Pose point2 = poseFactory.of(8.25, 8.75, 180);
	private final Pose point3Start = poseFactory.of(8.25, 8.75, 180);
	private final Pose point3 = poseFactory.of(60.75, 128.75, -100);
	private final Pose point3Control1 = poseFactory.of(30.75, 29.75, 0);
	private final Pose point3Control2 = poseFactory.of(0, 109.75, 0);
	private final Pose point3Control3 = poseFactory.of(54.75, 106.75, 0);
	private final Pose point4Start = poseFactory.of(60.75, 128.75, -90);
	private final Pose point4 = poseFactory.of(13.75, 90.75, 0);
	private final Pose point4Control1 = poseFactory.of(13.75, 72.75, 0);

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
		autoRoutine().schedule();
	}


	private Path path1() {
		return curve(startPose, path1Control1, path1End).linear(startPose, path1End);
	}


	private Path path2() {
		return line(path1End, point2).tangent()
				.with(Constants.foresightConfig.maxPathSpeed.at(intakePathSpeed));
	}


	private Path path3() {
		return curve(point3Start, point3Control1, point3Control2, point3Control3, point3).linear(point3Start, point3)
				.with(Constants.foresightConfig.maxPathSpeed.at(path3Speed));
	}


	private Path path4() {
		return curve(point4Start, point4Control1, point4).linear(point4Start, point4);
	}


	// spin up and feed for timeMs, then the race ends spin() and shoot()
	private Command shootFor(double timeMs) {
		return race(
				robot.flywheel.spin(),
				robot.shoot(),
				waitMs(timeMs)
		);
	}


	private Command autoRoutine() {
		return sequential(
				waitMs(initMenu.getDelaySeconds() * 1000),
				shootFor(firstShootTimeMs),
				follow(robot.follower, path1()),
				// intake until path 2 finishes
				deadline(
						sequential(
								race(
										follow(robot.follower, path2()),
										waitMs(path2TimeoutMs)
								),
								// follow() doesn't stop the follower when cut off, so hold where we are
								instant(() -> robot.follower.hold(robot.follower.pose()))
						),
						robot.intake.manual(() -> intakePower)
				),
				// keep intaking while stopped at the end of path 2, transfer stays off
				race(
						robot.intake.manual(() -> intakePower),
						waitMs(intakeHoldMs)
				),
				race(
						robot.transfer.manual(() -> transferPulsePower),
						waitMs(transferPulseMs)
				),
				// intake until path 3 finishes
				deadline(
						follow(robot.follower, path3()),
						robot.intake.manual(() -> intakePower)
				),
				shootFor(secondShootTimeMs),
				follow(robot.follower, path4()),
				robot.stopAll()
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
