package org.firstinspires.ftc.teamcode.subsystems.intake;


import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.subsystems.Subsystem;

import java.util.List;
import java.util.Locale;

/**
 * ivy even simpler intake
 * everything is an instant command
 */
@Configurable
public class EvenSimplerIntake implements Subsystem {
	public DcMotorEx motor;
	public ServoImplEx intakeServo; // 5 turn torque


	public enum State {
		STOPPED,
		HOLDING,
		INTAKING,
		OUTTAKING
	}


	public enum ServoPosition {
		DOWN(0.5),
		UP(0.37);
		public final double position;


		ServoPosition(double position) {
			this.position = position;
		}
	}


	private State state = State.STOPPED;
	private ServoPosition servoPosition = ServoPosition.UP;

	public static double intakingPower = 1.0;
	public static double outtakingPower = -1.0;
	public static double holdingPower = -0.05;


	public EvenSimplerIntake(OpMode opMode) {
		motor = opMode.hardwareMap.get(DcMotorEx.class, "intake");
		motor.setDirection(DcMotorSimple.Direction.REVERSE);
		motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
		motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
		motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

		intakeServo = opMode.hardwareMap.get(ServoImplEx.class, "intakeServo");
	}


	public Command intake() {
		return setPower(State.INTAKING, intakingPower);
	}


	public Command intake(double power) {
		return setPower(State.INTAKING, power);
	}


	public Command outtake() {
		return setPower(State.OUTTAKING, outtakingPower);
	}


	public Command outtake(double power) {
		return setPower(State.OUTTAKING, power);
	}


	public Command hold() {
		return setPower(State.HOLDING, holdingPower);
	}


	public Command hold(double power) {
		return setPower(State.HOLDING, power);
	}


	@Override
	public Command stop() {
		return setPower(State.STOPPED, 0.0);
	}


	public Command toggle() {
		return conditional(() -> state == State.INTAKING, stop(), intake());
	}


	public Command up() {
		return setPosition(ServoPosition.UP);
	}


	public Command down() {
		return setPosition(ServoPosition.DOWN);
	}


	private Command setPower(State state, double power) {
		return instant(() -> {
			this.state = state;
			motor.setPower(power);
		}).requiring(motor);
	}


	private Command setPosition(ServoPosition position) {
		return instant(() -> {
			if (!intakeServo.isPwmEnabled()) {
				intakeServo.setPwmEnable();
			}
			this.servoPosition = position;
			intakeServo.setPosition(position.position);
		}).requiring(intakeServo);
	}


	public State getState() {
		return state;
	}


	public ServoPosition getServoPosition() {
		return servoPosition;
	}


	// telemetry for robot controller
	@Override
	public List<String> getSimpleTelemetry() {
		return List.of(
				"Intake State: " + state,
				"Servo Position: " + servoPosition.position,
				"Power: " + String.format(Locale.US, "%.2f", motor.getPower())
		);
	}


	@Override
	public List<String> getDetailedTelemetry() {
		return getSimpleTelemetry();
	}
}
