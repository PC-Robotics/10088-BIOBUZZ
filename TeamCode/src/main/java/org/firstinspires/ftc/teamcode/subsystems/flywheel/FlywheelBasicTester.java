package org.firstinspires.ftc.teamcode.subsystems.flywheel;

import static org.firstinspires.ftc.teamcode.Utility.getMotorVelocityRPM;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Configurable
@TeleOp(name = "Flywheel Basic Tester")
public class FlywheelBasicTester extends OpMode {
	public enum Mode {
		POWER,
		CONTROLLER
	}


	public static Mode mode = Mode.POWER;

	public DcMotorEx left, right;
	public static double power = 0;
	public static int targetRPM = 0;

	private FlywheelController controller = new FlywheelController();

	private TelemetryManager panelsTelemetry;


	@Override
	public void init() {
		panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();


		left = hardwareMap.get(DcMotorEx.class, "flywheelLeft");
		left.setDirection(DcMotorSimple.Direction.REVERSE);
		left.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
		left.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
		left.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

		right = hardwareMap.get(DcMotorEx.class, "flywheelRight");
		right.setDirection(DcMotorSimple.Direction.FORWARD);
		right.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
		right.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
		right.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
	}


	@Override
	public void loop() {
		if (gamepad1.rightBumperWasPressed()) {
			mode = Mode.CONTROLLER;
		} else if (gamepad1.leftBumperWasPressed()) {
			mode = Mode.POWER;
		}

		double measuredRPM = (getMotorVelocityRPM(left, FlywheelShooter.TICKS_PER_REV) + getMotorVelocityRPM(right, FlywheelShooter.TICKS_PER_REV)) / 2;
		if (mode == Mode.POWER) {
			left.setPower(power);
			right.setPower(power);
		} else if (mode == Mode.CONTROLLER) {
			controller.setTarget(targetRPM);
			double commandedPower = controller.update(measuredRPM);
			left.setPower(commandedPower);
			right.setPower(commandedPower);
		}

		panelsTelemetry.addData("Measured RPM", measuredRPM);
		panelsTelemetry.addData("Target RPM", targetRPM);
		panelsTelemetry.addData("Commanded Power", left.getPower());
		panelsTelemetry.addData("Mode", mode);
		panelsTelemetry.addData("Current", left.getCurrent(CurrentUnit.AMPS));

		panelsTelemetry.update(telemetry);
	}
}
