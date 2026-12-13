package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.firstinspires.ftc.teamcode.Utility.normalizePowers;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Configurable
@TeleOp(name = "Basic", group = "Simple")
public class BasicTeleOp extends OpMode {
	public static boolean flywheelLeftReversed = true;
	public static boolean flywheelRightReversed = false;
	public static double flywheelTicksPerRev = 28; // bare motor encoder (goBILDA/REV 1:1)
	public static double flywheelPowerStep = 0.05;

	private DcMotorEx frontLeft, backLeft, frontRight, backRight, intake, transfer, flywheelLeft, flywheelRight;

	private double flywheelPower = 0.8;
	private boolean running = false;

	private final double[] powers = new double[4];


	@Override
	public void init() {
		frontLeft = motorInit(hardwareMap, "frontLeft", DcMotorSimple.Direction.REVERSE);
		backLeft = motorInit(hardwareMap, "backLeft", DcMotorSimple.Direction.REVERSE);
		frontRight = motorInit(hardwareMap, "frontRight", DcMotorSimple.Direction.FORWARD);
		backRight = motorInit(hardwareMap, "backRight", DcMotorSimple.Direction.FORWARD);
		intake = motorInit(hardwareMap, "intake", DcMotorSimple.Direction.FORWARD);
		transfer = motorInit(hardwareMap, "transfer", DcMotorSimple.Direction.REVERSE);
		flywheelLeft = motorInit(hardwareMap, "flywheelLeft", direction(flywheelLeftReversed));
		flywheelRight = motorInit(hardwareMap, "flywheelRight", direction(flywheelRightReversed));

		frontLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
		backLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
		frontRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
		backRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
		intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
		transfer.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
		flywheelLeft.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
		flywheelRight.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
		flywheelLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
		flywheelRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
	}


	@Override
	public void loop() {
		mecanumDrive(gamepad1.left_stick_y, -gamepad1.left_stick_x, gamepad1.right_stick_x, false);

		if (gamepad2.right_trigger > 0.1) {
			intake.setPower(-gamepad2.right_trigger);
		} else if (gamepad2.right_bumper) {
			intake.setPower(0.5);
		} else {
			intake.setPower(0);
		}


		if (gamepad2.leftBumperWasPressed()) {
			running = !running;
		}

		if (gamepad2.dpadUpWasPressed()) {
			flywheelPower = Math.min(1.0, flywheelPower + flywheelPowerStep);
		} else if (gamepad2.dpadDownWasPressed()) {
			flywheelPower = Math.max(0.0, flywheelPower - flywheelPowerStep);
		}

		// read live so Panels changes apply without restarting
		flywheelLeft.setDirection(direction(flywheelLeftReversed));
		flywheelRight.setDirection(direction(flywheelRightReversed));

		if (running) {
			flywheelLeft.setPower(flywheelPower);
			flywheelRight.setPower(flywheelPower);
		} else {
			flywheelLeft.setPower(0);
			flywheelRight.setPower(0);
		}

		if (gamepad1.left_trigger > 0.1) {
			transfer.setPower(1);
		} else if (gamepad1.left_bumper) {
			transfer.setPower(-1);
		} else {
			transfer.setPower(0);
		}


		telemetry.addData("Flywheel Power", "%.2f", flywheelPower);
		// raw ticks/sec avoids depending on the motor type chosen in the RC hardware config
		double leftTicksPerSec = flywheelLeft.getVelocity();
		double rightTicksPerSec = flywheelRight.getVelocity();
		telemetry.addData("Left ticks/s", leftTicksPerSec);
		telemetry.addData("Right ticks/s", rightTicksPerSec);
		telemetry.addData("Actual RPM", leftTicksPerSec / flywheelTicksPerRev * 60);
		telemetry.addData("Actual RPM (Right)", rightTicksPerSec / flywheelTicksPerRev * 60);
		telemetry.addData("Flywheel on", running);

		telemetry.update();
	}


	@Override
	public void stop() {
		setMotorPowers(0, 0, 0, 0);
		intake.setPower(0);
		transfer.setPower(0);
		flywheelLeft.setPower(0);
		flywheelRight.setPower(0);
	}


	public static DcMotorEx motorInit(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction) {
		DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
		motor.setDirection(direction);
		motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
		motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
		motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
		return motor;
	}


	private static DcMotorSimple.Direction direction(boolean reversed) {
		return reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
	}


	public void mecanumDrive(double straight, double strafe, double turn, boolean fineControl) {
		// calculate powers
		powers[0] = straight + strafe + turn; // front left power
		powers[1] = straight - strafe + turn; // back left power
		powers[2] = straight - strafe - turn; // front right power
		powers[3] = straight + strafe - turn; // back right power

		// powers array is updated inside this method
		normalizePowers(powers);

		for (int i = 0; i < 4; i++) {
			if (fineControl) {
				powers[i] *= 0.5;
			}
		}

		setMotorPowers(powers);
	}


	public void setMotorPowers(double[] powers) {
		if (powers.length == 4) {
			setMotorPowers(powers[0], powers[1], powers[2], powers[3]);
		} else {
			throw new IllegalArgumentException("Powers array must have exactly 4 elements");
		}
	}


	public void setMotorPowers(double frontLeftPower, double backLeftPower, double frontRightPower, double backRightPower) {
		frontLeft.setPower(frontLeftPower);
		backLeft.setPower(backLeftPower);
		frontRight.setPower(frontRightPower);
		backRight.setPower(backRightPower);
	}

}