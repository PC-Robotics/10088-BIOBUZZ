package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static org.firstinspires.ftc.teamcode.Utility.applyDeadzone;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Poses;
import org.firstinspires.ftc.teamcode.Utility;

@Configurable
public class Drivetrain implements Subsystem {
	public enum Mode {
		MANUAL,
		AUTO_AIM
	}


	// auto aim heading lock - TODO tune
	public static double HEADING_KP = 0.0;
	public static double HEADING_KI = 0.0;
	public static double HEADING_KD = 0.0;

	private Follower follower;
	private final Mecanum motors;
	private final boolean fieldCentric;
	private Mode mode = Mode.MANUAL;
	Pose pose;
	Pose anchor;
	// gains are copied in each loop so Panels changes apply live
	PIDController headingPID = new PIDController(HEADING_KP, HEADING_KI, HEADING_KD);
	final static double DEADZONE = 0.1;


	public Drivetrain(OpMode opMode, Follower follower, boolean fieldCentric) {
		this.follower = follower;
		this.fieldCentric = fieldCentric;
		motors = ((Mecanum) follower.drivetrain);
	}


	public void teleOpDrive(double forward, double strafe, double turn, double speedMultiplier) {
		pose = follower.pose(); // cache ts

		forward = applyDeadzone(forward, DEADZONE);
		strafe = applyDeadzone(strafe, DEADZONE);
		turn = applyDeadzone(turn, DEADZONE);

		switch (mode) {
			case MANUAL:
				anchor = null;
				DrivePowers powers = new DrivePowers(
						forward * speedMultiplier,
						strafe * speedMultiplier,
						turn * speedMultiplier
				);
				if (fieldCentric) {
					powers = ManualDrive.fieldCentric(powers, pose.heading());
				}
				follower.manual(powers);
				break;
			case AUTO_AIM:
				DrivePowers translational;
				double hiveTheta = Utility.polarTo(pose, Poses.HIVE)[1];

				// TODO - remove in comp, it increases loop times a bunch
				// this is to live refresh pid values from panels (idk if its even needed)
				headingPID.kP = HEADING_KP;
				headingPID.kI = HEADING_KI;
				headingPID.kD = HEADING_KD;

				if (forward * forward + strafe * strafe >= DEADZONE * DEADZONE) { // if driving,
					anchor = null;
					translational = new DrivePowers(
							forward * speedMultiplier,
							strafe * speedMultiplier,
							0
					); // calculate translational powers
					if (fieldCentric) {
						translational = ManualDrive.fieldCentric(translational, pose.heading());
					}
					// drive with heading lock onto hive
					follower.manual(ManualDrive.headingLock(follower, headingPID, translational, hiveTheta));
				} else { // if not driving
					if (anchor == null) { // if we dont have a stopping point
						// pedropathing tells us the predicted stopping point if we were to brake
						Pose brakeDistance = ((Foresight) follower.algorithm()).getBrakeDisplacement(follower.twist(), pose.heading());
						anchor = pose.plus(brakeDistance); // we add that to our current pose to get our anchor
					}
					follower.hold(anchor.withHeading(hiveTheta)); // and then hold with heading lock onto hive
				}
		}
	}


	public Command resetHeading() {
		return instant(() -> follower.setPose(follower.pose().withHeading(0)));
	}


	// placeholder
	@Override
	public Command stop() {
		return instant(() -> {
			anchor = null;
			motors.stop(true);
		});
	}
}
