package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.InitMenu;
import org.firstinspires.ftc.teamcode.Robot;

@Configurable
@TeleOp(name = "Robot TeleOp")
public class RobotTeleOp extends OpMode {
	public static double rpmStep = 100;
	public static double intakeReversePower = 0.5;
	public static double transferIntakePower = 0.95;
	public static double transferOuttakePower = 0.5;
	public static double triggerThreshold = 0.1;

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

		// these run for the whole match and read the gamepad every loop
		robot.intake.manual(() -> {
			if (gamepad2.right_trigger > triggerThreshold) { // trigger takes priority
				// while shooting, cap at the same feed power the shoot() command uses
				return robot.flywheel.isSpinning()
						? Math.min(gamepad2.right_trigger, Robot.SHOOT_INTAKE_POWER)
						: gamepad2.right_trigger;
			} else if (gamepad2.right_bumper) {
				return -intakeReversePower;
			}
			return 0.0;
		}).schedule();

		robot.transfer.manual(() -> {
			if (gamepad2.left_trigger > triggerThreshold) { // trigger takes priority
				return robot.flywheel.isSpinning() ? Robot.SHOOT_TRANSFER_POWER : transferIntakePower;
			} else if (gamepad2.left_bumper) {
				return -transferOuttakePower;
			}
			return 0.0;
		}).schedule();
	}


	@Override
	public void loop() {
		// drive is set before robot.periodic(), which calls follower.update()
		robot.drivetrain.teleOpDrive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, 1.0);

		if (gamepad1.optionsWasPressed()) {
			robot.drivetrain.resetHeading().schedule();
		}

		// shooter
		if (gamepad1.leftBumperWasPressed()) {
			robot.flywheel.toggleSpin().schedule();
		}

		if (gamepad1.dpadUpWasPressed()) {
			robot.flywheel.adjustManualRPM(rpmStep);
		} else if (gamepad1.dpadDownWasPressed()) {
			robot.flywheel.adjustManualRPM(-rpmStep);
		}

		robot.periodic();
	}


	@Override
	public void stop() {
		robot.stop();
	}
}
