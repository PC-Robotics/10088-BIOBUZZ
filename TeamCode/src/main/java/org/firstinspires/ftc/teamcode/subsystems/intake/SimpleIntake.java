package org.firstinspires.ftc.teamcode.subsystems.intake;


import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.Subsystem;

import java.util.List;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * Simple intake subystem
 * Intake, Holds, Outtakes.
 * Single motor without encoder cable
 */
@Configurable
public class SimpleIntake implements Subsystem {
	public DcMotorEx motor;


	public enum State {
		STOPPED,
		HOLDING, // not used
		INTAKING,
		OUTTAKING
	}


	public static State simpleIntakeState = State.STOPPED;

	public static double holdingPower = -0.05;
	public static double intakingPower = 1.0;
	public static double outtakingPower = -0.3;


	public SimpleIntake(OpMode opMode) {
		motor = opMode.hardwareMap.get(DcMotorEx.class, "intake");
		motor.setDirection(DcMotorSimple.Direction.REVERSE);
		motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
		motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
		motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
	}


	public Command intake() {
		return Command.build() // runs continuously until interrupted
				.setStart(() -> { // only runs on first loop
					simpleIntakeState = SimpleIntake.State.INTAKING; // set state
					motor.setPower(intakingPower);
				}).setDone(() -> false) // hold motor until interrupted
				.requiring(motor);
	}


	@Override
	public Command stop() {
		return instant(() -> { // only runs one loop
			simpleIntakeState = State.STOPPED;
			motor.setPower(0.0);
		}).requiring(motor);
	}


	public Command hold() {
		return instant(() -> { // only runs one loop
			simpleIntakeState = State.HOLDING;
			motor.setPower(holdingPower);
		}).requiring(motor);
	}


	public Command outtake() {
		return instant(() -> { // only runs one loop
			simpleIntakeState = State.OUTTAKING;
			motor.setPower(outtakingPower);
		}).requiring(motor);
	}


	public Command toggle() {
		return conditional(() -> simpleIntakeState == State.INTAKING, stop(), intake());
	}


	// only for teleop
	public Command manual(DoubleSupplier power) {
		return Command.build() // runs continuously until interrupted
				.setExecute(() -> {
					double p = power.getAsDouble();
					if (p > 0) {
						simpleIntakeState = State.INTAKING;
					} else if (p < 0) {
						simpleIntakeState = State.OUTTAKING;
					} else {
						simpleIntakeState = State.STOPPED;
					}
					motor.setPower(p);
				}).setDone(() -> false)
				.setEnd(endCondition -> motor.setPower(0.0))
				.requiring(motor);
	}


	// telemetry for robot controller
	@Override
	public List<String> getSimpleTelemetry() {
		return List.of(
				"Intake State: " + simpleIntakeState,
				"Power: " + String.format(Locale.US, "%.2f", motor.getPower())
		);
	}


	@Override
	public List<String> getDetailedTelemetry() {
		return getSimpleTelemetry();
	}
}
