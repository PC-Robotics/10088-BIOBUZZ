package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.firstinspires.ftc.teamcode.Utility.applyDeadzone;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.InitMenu;
import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name = "Robot TeleOp")
public class RobotTeleOp extends OpMode {
	private Robot robot;
	private InitMenu initMenu;


	@Override
	public void init() {
		robot = new Robot(this, false);
		initMenu = new InitMenu(this);
	}


	@Override

	public void init_loop() {
		initMenu.update();
	}


	@Override
	public void start() {
		robot.setAlliance(initMenu.getAlliance());

		robot.intake.manual(() -> {
			if (gamepad2.right_trigger > 0.1) {
				return robot.flywheel.isSpinning()
						? Math.min(gamepad2.right_trigger, Robot.SHOOT_INTAKE_POWER)
						: gamepad2.right_trigger;
			} else if (gamepad2.right_bumper) {
				return -0.5;
			}
			return 0.0;
		}).schedule();

		robot.transfer.manual(() -> {
			if (gamepad2.left_trigger > 0.1) {
				return robot.flywheel.isSpinning() ? Robot.SHOOT_TRANSFER_POWER : 0.95;
			} else if (gamepad2.left_bumper) {
				return -0.5;
			}
			return 0.0;
		}).schedule();
	}


	@Override
	public void loop() {
		// TODO - follower before drivetrain perchance
		robot.drivetrain.teleOpDrive(
				applyDeadzone(-gamepad1.left_stick_y, 0.1),
				applyDeadzone(-gamepad1.left_stick_x, 0.1),
				applyDeadzone(-gamepad1.right_stick_x, 0.1),
				1.0
		);

		if (gamepad1.optionsWasPressed()) {
			robot.drivetrain.resetHeading().schedule();
		}

		// shooter
		if (gamepad1.leftBumperWasPressed()) {
			robot.flywheel.toggleSpin().schedule();
		}

		// rpm step
		if (gamepad1.dpadUpWasPressed()) {
			robot.flywheel.adjustManualRPM(100);
		} else if (gamepad1.dpadDownWasPressed()) {
			robot.flywheel.adjustManualRPM(-100);
		}

		robot.periodic();
	}


	@Override
	public void stop() {
		robot.stop();
	}
}
