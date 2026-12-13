package org.firstinspires.ftc.teamcode.subsystems.flywheel;

public final class ShotSolution {
	private final int targetRPM;
	private final double heading;


	public ShotSolution(int targetRPM, double heading) {
		this.targetRPM = targetRPM;
		this.heading = heading;
	}


	public int getTargetRPM() {
		return targetRPM;
	}


	public double getHeading() {
		return heading;
	}


	public boolean isValid() {
		return targetRPM > 0;
	}
}