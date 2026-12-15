package org.firstinspires.ftc.teamcode.subsystems.transfer;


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

/**
 * ivy even simpler transfer
 * everything is an instant command
 */
@Configurable
public class EvenSimplerTransfer implements Subsystem {
	public DcMotorEx motor;


	public enum State {
		STOPPED,
		TRANSFERRING,
		REVERSING
	}


	private State state = State.STOPPED;

	public static double transferPower = 1.0;
	public static double reversePower = -1.0;


	public EvenSimplerTransfer(OpMode opMode) {
		motor = opMode.hardwareMap.get(DcMotorEx.class, "transfer");
		motor.setDirection(DcMotorSimple.Direction.REVERSE);
		motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
		motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
		motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
	}


	public Command transfer() {
		return setPower(State.TRANSFERRING, transferPower);
	}


	public Command transfer(double power) {
		return setPower(State.TRANSFERRING, power);
	}


	public Command reverse() {
		return setPower(State.REVERSING, reversePower);
	}


	public Command reverse(double power) {
		return setPower(State.REVERSING, power);
	}


	@Override
	public Command stop() {
		return setPower(State.STOPPED, 0.0);
	}


	public Command toggle() {
		return conditional(() -> state == State.TRANSFERRING, stop(), transfer());
	}


	private Command setPower(State state, double power) {
		return instant(() -> {
			this.state = state;
			motor.setPower(power);
		}).requiring(motor);
	}


	public State getState() {
		return state;
	}


	// telemetry for robot controller
	@Override
	public List<String> getSimpleTelemetry() {
		return List.of(
				"Transfer State: " + state,
				"Transfer Power: " + String.format(Locale.US, "%.2f", motor.getPower())
		);
	}


	@Override
	public List<String> getDetailedTelemetry() {
		return getSimpleTelemetry();
	}
}
