package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.firstinspires.ftc.teamcode.Utility.applyDeadzone;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.InitMenu;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.EvenSimplerIntake;
import org.firstinspires.ftc.teamcode.subsystems.transfer.EvenSimplerTransfer;

@TeleOp(name = "Robot TeleOp")
public class RobotTeleOp extends OpMode {
	private Robot robot;
	private InitMenu initMenu;
	private int lastIntakeInput = 0;
	private int lastTransferInput = 0;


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

		// lowk some bs i should prob put this into the intake/transfer subsystems but i dont feel like it rn
		int intakeInput = gamepad2.right_trigger > 0.1 ? 1 : gamepad2.right_bumper ? -1 : 0;
		if (intakeInput != lastIntakeInput) {
			if (intakeInput == 1) {
				robot.intake.intake(robot.flywheel.isSpinning() ? Robot.SHOOT_INTAKE_POWER : EvenSimplerIntake.intakingPower).schedule();
			} else if (intakeInput == -1) {
				robot.intake.outtake().schedule();
			} else {
				robot.intake.stop().schedule();
			}
			lastIntakeInput = intakeInput;
		}

		int transferInput = gamepad2.left_trigger > 0.1 ? 1 : gamepad2.left_bumper ? -1 : 0;
		if (transferInput != lastTransferInput) {
			if (transferInput == 1) {
				robot.transfer.transfer(robot.flywheel.isSpinning() ? Robot.SHOOT_TRANSFER_POWER : EvenSimplerTransfer.transferPower)
						.schedule();
			} else if (transferInput == -1) {
				robot.transfer.reverse().schedule();
			} else {
				robot.transfer.stop().schedule();
			}
			lastTransferInput = transferInput;
		}

		if (gamepad2.dpadUpWasPressed()) {
			robot.intake.up().schedule();
		} else if (gamepad2.dpadDownWasPressed()) {
			robot.intake.down().schedule();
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
