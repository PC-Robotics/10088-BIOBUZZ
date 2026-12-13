package org.firstinspires.ftc.teamcode.subsystems.flywheel;

import com.bylazar.configurables.annotations.Configurable;

// TODO - add hysteresis and maybe a better close-range contoller (pidf??)
@Configurable
public class FlywheelController {
	public static double MAX_POWER = 1.0;
	public static int BANG_BANG_THRESHOLD = 300;
	public static double READY_TOLERANCE = 0.02; // fraction of target rpm

	// DONT TOUCH THIS UNLESS TUNING
	public static double kP = 0.005;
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

		return Math.max(0.0, Math.min(MAX_POWER, kF * target + kP * error));
	}


	public void setTarget(int targetRPM) {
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
