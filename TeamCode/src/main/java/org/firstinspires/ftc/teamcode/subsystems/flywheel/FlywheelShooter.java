package org.firstinspires.ftc.teamcode.subsystems.flywheel;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.Utility.getMotorVelocityRPM;
import static org.firstinspires.ftc.teamcode.Utility.polarTo;

import androidx.annotation.NonNull;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.Subsystem;

import java.util.EnumMap;
import java.util.List;
import java.util.Locale;

// shooter class. It can hot-load different shot calculation methods if one fails.
@Configurable
public class FlywheelShooter implements Subsystem {
	public enum State {
		STOPPED,
		SPINNING
	}


	// motors face each other on the shaft, so exactly one must be reversed
	public static boolean LEFT_REVERSED = false;
	public static boolean RIGHT_REVERSED = true;
	public static double TICKS_PER_REV = 28; // bare motor encoder (goBILDA/REV 1:1)

	public DcMotorEx left, right;

	private final FlywheelController controller = new FlywheelController();

	private State flywheelState = State.STOPPED;

	private ShotCalculatorMode shotCalculatorMode;

	private double commandedPower = 0.0;
	private double targetRPM = 0.0;
	private double currentRPM = 0.0; // read once per loop in periodic()

	private Pose robotPose;
	private Pose goalPose;
	private ShotSolution currentShotSolution = new ShotSolution(0.0, 0.0);

	private final EnumMap<ShotCalculatorMode, ShotCalculator> calculators = new EnumMap<>(ShotCalculatorMode.class);
	private final ShotCalculatorManual manualCalculator = new ShotCalculatorManual();


	public FlywheelShooter(OpMode opMode, @NonNull ShotCalculatorMode shotCalculatorMode) {
		this.shotCalculatorMode = shotCalculatorMode;

		calculators.put(ShotCalculatorMode.MANUAL, manualCalculator);
		calculators.put(ShotCalculatorMode.LOOKUP, new ShotCalculatorLookup());
		calculators.put(ShotCalculatorMode.PROPORTIONAL, new ShotCalculatorProportional());
		calculators.values().forEach(ShotCalculator::init);

		left = opMode.hardwareMap.get(DcMotorEx.class, "flywheelLeft");
		left.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
		left.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
		left.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

		right = opMode.hardwareMap.get(DcMotorEx.class, "flywheelRight");
		right.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
		right.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
		right.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
	}

	// driver commands
	// new schedule interrupts running command


	public Command spin() {
		return Command.build()
				.setStart(() -> {
					flywheelState = State.SPINNING;
					controller.reset();
				}).setExecute(() -> {
					// read live so Panels changes apply without restarting
					left.setDirection(LEFT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
					right.setDirection(RIGHT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

					controller.setTarget(targetRPM);
					commandedPower = controller.update(currentRPM);
					left.setPower(commandedPower);
					right.setPower(commandedPower);
				})
				.setDone(() -> false)
				.setEnd(endCondition -> stopAction())
				.requiring(left, right);
	}


	@Override
	public Command stop() {
		return instant(this::stopAction).requiring(left, right);
	}


	private void stopAction() {
		flywheelState = State.STOPPED;
		commandedPower = 0.0;
		left.setPower(0.0);
		right.setPower(0.0);
	}


	public Command toggleSpin() {
		// decided when built (button press), not in conditional(): interrupting spin() sets STOPPED first
		return flywheelState == State.SPINNING ? stop() : spin();
	}


	// run every single loop
	@Override
	public Command periodic() {
		// scheduled before spin(), so spin() sees this loop's reading
		return infinite(() -> {
			currentRPM = measuredRPM();
			updateShotSolution();
		});
	}


	private double measuredRPM() {
		return (getMotorVelocityRPM(left, TICKS_PER_REV) + getMotorVelocityRPM(right, TICKS_PER_REV)) / 2.0;
	}


	// controller-derived values (error) are only meaningful while it's being updated
	private boolean controllerRunning() {
		return flywheelState == State.SPINNING;
	}


	private void updateShotSolution() {
		ShotCalculator active = calculators.getOrDefault(shotCalculatorMode, manualCalculator);

		if (robotPose != null) {
			active.updateRobotPose(robotPose);
		}
		if (goalPose != null) {
			active.updateGoalPose(goalPose);
		}

		currentShotSolution = active.run();
		targetRPM = currentShotSolution.getTargetRPM();
	}


	public boolean isReadyToShoot() {
		return flywheelState == State.SPINNING
				&& currentShotSolution.isValid()
				&& controller.isAtTarget();
	}


	public boolean isSpinning() {
		return flywheelState == State.SPINNING;
	}


	// telemetry for robot controller
	@Override
	public List<String> getSimpleTelemetry() {
		return List.of(
				"Flywheel State:" + flywheelState,
				"Calculator Mode:" + shotCalculatorMode,
				"Manual RPM:" + String.format(Locale.US, "%.2f", manualCalculator.getRPM()),
				"Current RPM:" + String.format(Locale.US, "%.2f", currentRPM),
				"Ready To Shoot:" + isReadyToShoot(),
				"Power:" + String.format(Locale.US, "%.2f", commandedPower)
		);
	}


	@Override
	public List<String> getDetailedTelemetry() {
		return List.of(
				"Flywheel State:" + flywheelState,
				"At Target:" + controller.isAtTarget(),
				"Calculator Mode:" + shotCalculatorMode,
				"Manual RPM:" + String.format(Locale.US, "%.2f", manualCalculator.getRPM()),
				"Commanded Power:" + String.format(Locale.US, "%.2f", commandedPower),
				"Current RPM:" + String.format(Locale.US, "%.2f", currentRPM),
				"Target RPM:" + String.format(Locale.US, "%.2f", targetRPM),
				"Error:" + String.format(Locale.US, "%.2f", controllerRunning() ? controller.getError() : Double.NaN),
				"Shot Valid:" + currentShotSolution.isValid(),
				"Shot Distance:" + (robotPose != null && goalPose != null ? String.format(Locale.US, "%.2f", polarTo(robotPose, goalPose)[0]) : "N/A"),
				"Ready To Shoot:" + isReadyToShoot()
		);
	}


	// getters and setters
	public void adjustManualRPM(double delta) {
		manualCalculator.adjustRPM(delta);
	}


	public void setShotCalculatorMode(@NonNull ShotCalculatorMode shotCalculatorMode) {
		this.shotCalculatorMode = shotCalculatorMode;
	}


	public void updateRobotPose(Pose robotPose) {
		this.robotPose = robotPose;
	}


	public void updateGoalPose(Pose goalPose) {
		this.goalPose = goalPose;
	}
}
