package org.firstinspires.ftc.teamcode.subsystems.transfer;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.Subsystem;

import java.util.List;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/**
 * Simple transfer subsystem
 * Feeds from the intake up to the shooter.
 * Single motor without encoder cable
 */
public class SimpleTransfer implements Subsystem {
	public DcMotorEx motor;


	public SimpleTransfer(OpMode opMode) {
		motor = opMode.hardwareMap.get(DcMotorEx.class, "transfer");
		motor.setDirection(DcMotorSimple.Direction.REVERSE);
		motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
		motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
		motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
	}


	// driver control: reads the power every loop, positive feeds toward the shooter
	public Command manual(DoubleSupplier power) {
		return Command.build() // runs continuously until interrupted
				.setExecute(() -> motor.setPower(power.getAsDouble()))
				.setDone(() -> false)
				.setEnd(endCondition -> motor.setPower(0.0))
				.requiring(motor);
	}


	@Override
	public Command stop() {
		return instant(() -> motor.setPower(0.0)).requiring(motor);
	}


	// telemetry for robot controller
	@Override
	public List<String> getSimpleTelemetry() {
		return List.of(
				"Transfer Power: " + String.format(Locale.US, "%.2f", motor.getPower())
		);
	}


	@Override
	public List<String> getDetailedTelemetry() {
		return getSimpleTelemetry();
	}
}
