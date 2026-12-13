package org.firstinspires.ftc.teamcode.subsystems.flywheel;

import com.bylazar.configurables.annotations.Configurable;

// bang bang far from target, P + feedforward near it
@Configurable
public class FlywheelController {
	public static double MAX_POWER = 1.0;

	// below target by more than this (rpm), run full power
	public static double BANG_BANG_THRESHOLD = 300;

	// within this fraction of target counts as ready to shoot
	public static double READY_TOLERANCE = 0.02;

	// live tunable in Panels (read every update)
	public static double kP = 0.005;
	// power per rpm, holds speed at zero error. 1/6000 = full power at a bare 6000 rpm motor's free
	// speed; raise it if the wheel settles below target, lower it if above
	public static double kF = 0.000205;

	private double target = 0.0;
	private double error = 0.0;


	public double update(double measuredRPM) {
		error = target - measuredRPM;

		if (target <= 0.0) {
			return 0.0;
		}
		if (error > BANG_BANG_THRESHOLD) {
			return MAX_POWER;
		}

		// negative output (above target) clamps to 0 so the wheel coasts down
		return Math.max(0.0, Math.min(MAX_POWER, kF * target + kP * error));
	}


	public void setTarget(double targetRPM) {
		target = Math.max(0.0, targetRPM);
	}


	public void reset() {
		error = 0.0;
	}


	public boolean isAtTarget() {
		return target > 0.0 && Math.abs(error) <= target * READY_TOLERANCE;
	}


	public double getError() {
		return error;
	}
}
