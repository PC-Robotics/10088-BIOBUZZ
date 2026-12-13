package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerLog;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.TwoStateServo;
import org.firstinspires.ftc.teamcode.subsystems.flywheel.FlywheelShooter;
import org.firstinspires.ftc.teamcode.subsystems.flywheel.ShotCalculatorMode;
import org.firstinspires.ftc.teamcode.subsystems.intake.SimpleIntake;
import org.firstinspires.ftc.teamcode.subsystems.transfer.SimpleTransfer;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.Supplier;

@Configurable
public class Robot {
	// shoot procedure feed powers
	public static double SHOOT_INTAKE_POWER = 0.75;
	public static double SHOOT_TRANSFER_POWER = 0.75;

	private OpMode myOpMode;   // gain access to methods in the calling OpMode (iterative or linear).
	public TelemetryManager telemetry;

	public Drivetrain drivetrain;
	public SimpleIntake intake;
	public SimpleTransfer transfer;
	public FlywheelShooter flywheel;
	private Subsystem[] subsystems;

	public boolean isRobotCentric = false;

	// pedro
	public Follower follower;
	public static Alliance alliance = Alliance.BLUE;

	private Timer loop;
	public int loops = 0;
	public int totalLoops = 0;

	public double loopTime = 0, lastLoopTime = 0;
	private List<LynxModule> hubs;

	// overengineered telemetry
	private final List<Supplier<List<String>>> telemetrySources = new ArrayList<>();

	public Pose currentPose;
	public static Pose endPose;

	private static PoseFactory poses = PoseFactory.radians();

	// static variables are saved between auto and teleop so this variable helps us do that
	public static Pose scorePose; // legacy from decode

	static { // run once at init
		buildPoses();
	}

	private static void buildPoses() {
		scorePose = poses.of(56, 18, Math.toRadians(315));
	}


	private FollowerLog followerLog;


	public Robot(OpMode opMode, boolean isRobotCentric) {
		this.myOpMode = opMode;
		this.isRobotCentric = isRobotCentric;
		this.telemetry = PanelsTelemetry.INSTANCE.getTelemetry();

		follower = Constants.create(myOpMode.hardwareMap).withLogger(log -> this.followerLog = log);

		drivetrain = new Drivetrain(myOpMode, follower, !isRobotCentric);
		intake = new SimpleIntake(myOpMode);
		transfer = new SimpleTransfer(myOpMode);
		flywheel = new FlywheelShooter(myOpMode, ShotCalculatorMode.MANUAL);
		subsystems = new Subsystem[] {
				drivetrain,
				intake,
				transfer,
				flywheel,
		};


		hubs = myOpMode.hardwareMap.getAll(LynxModule.class);
		for (LynxModule h : hubs) {
			h.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
		}

		loop = new Timer();
		loop.reset();

		Scheduler.reset();
		for (Subsystem s : subsystems) {
			Scheduler.schedule(s.stop());
		}


		for (Subsystem s : subsystems) {
			Command periodic = s.periodic();
			if (periodic != null) {
				Scheduler.schedule(periodic);
			}
		}


		currentPose = null;
		this.isRobotCentric = isRobotCentric;
	}


	public void periodic() {
		// for loop timing
		loops++;
		totalLoops++;
		if (loops == 10) {
			double now = loop.milliseconds();
			loopTime = (now - lastLoopTime) / 10;
			lastLoopTime = now;
			loops = 0;
		}

		follower.update();
		currentPose = follower.pose();
		Poses.updateForRobotPose(currentPose);

		flywheel.updateRobotPose(currentPose);
		flywheel.updateGoalPose(scorePose);

		Scheduler.execute();

		reloadTelemetry();
	}


	public void reloadTelemetry() {
		List<String> lines = new ArrayList<>();

		lines.add("Alliance:" + alliance);
		lines.add("Pose:" + currentPose);
		lines.add("Loop Time (ms):" + String.format(Locale.US, "%.2f", loopTime));
		if (followerLog != null) {
			lines.add("Follow State:" + followerLog.followState());
		}

		// get telemetry from opmode
		for (Supplier<List<String>> source : telemetrySources) {
			lines.addAll(source.get());
		}

		// get telemetry from subsystems
		for (Subsystem s : subsystems) {
			lines.addAll(s.getSimpleTelemetry());
		}

		telemetry.debug(lines.toArray(new String[0]));
		telemetry.update(myOpMode.telemetry);
	}


	public void addTelemetrySource(Supplier<List<String>> source) {
		telemetrySources.add(source);
	}


	public void stop() {
		endPose = follower.pose();
		follower.stop();

		Scheduler.reset();
		for (Subsystem s : subsystems) {
			Scheduler.schedule(s.stop());
		}
		Scheduler.execute();
	}


	/**
	 * Feeds with the intake and transfer only while the flywheel is ready to shoot, pausing while it
	 * recovers speed after each shot. Runs until interrupted. Does not spin the flywheel; run
	 * flywheel.spin() alongside it (e.g. in a race).
	 */
	public Command shoot() {
		return parallel(
				intake.manual(() -> flywheel.isReadyToShoot() ? SHOOT_INTAKE_POWER : 0.0),
				transfer.manual(() -> flywheel.isReadyToShoot() ? SHOOT_TRANSFER_POWER : 0.0)
		);
	}


	// stops every mechanism and the drivetrain
	public Command stopAll() {
		return parallel(
				instant(follower::stop),
				drivetrain.stop(),
				intake.stop(),
				transfer.stop(),
				flywheel.stop()
		);
	}


	public void setAlliance(Alliance alliance) {
		Robot.alliance = alliance;
	}


	public FollowerLog getFollowerLog() {
		return followerLog;
	}


	public double getLoopTime() { // ms
		return loopTime;
	}
}