package org.firstinspires.ftc.teamcode.subsystems.flywheel;

import static org.firstinspires.ftc.teamcode.Utility.polarTo;

import com.pedropathing.math.Pose;

public class ShotCalculatorManual implements ShotCalculator {
	private Pose robotPose;
	private Pose goalPose;

	private int rpm = 4500;


	@Override
	public ShotSolution run() {
		double heading = 0.0;
		if (robotPose != null && goalPose != null) {
			heading = polarTo(robotPose, goalPose)[1];
		}

		return new ShotSolution(rpm, heading);
	}


	@Override
	public void init() {
		reset();
	}


	@Override
	public void reset() {
		robotPose = null;
		goalPose = null;
	}


	@Override
	public void updateRobotPose(Pose robotPose) {
		this.robotPose = robotPose;
	}


	@Override
	public void updateGoalPose(Pose goalPose) {
		this.goalPose = goalPose;
	}


	public int getRPM() {
		return rpm;
	}


	public void setRPM(int rpm) {
		this.rpm = Math.max(0, rpm);
	}


	public void adjustRPM(int delta) {
		setRPM(rpm + delta);
	}
}
