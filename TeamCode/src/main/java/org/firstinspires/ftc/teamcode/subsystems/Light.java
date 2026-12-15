package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Poses;
import org.firstinspires.ftc.teamcode.Utility;

import java.util.List;

// green = in position, ready to shoot
// yellow = not in position, ready to shoot
// blue = in position, not ready to shoot
// red = not in position, not ready to shoot
@Configurable
public class Light implements Subsystem {
	public enum Color {
		OFF(0.0),
		RED(0.29),
		YELLOW(0.388),
		GREEN(0.5),
		BLUE(0.611);

		public final double position;


		Color(double position) {
			this.position = position;
		}
	}


	public static double MIN_DISTANCE = 24;
	public static double MAX_DISTANCE = 120;
	public static double HEADING_TOLERANCE = 5; // degrees

	private final Servo light;
	private Pose robotPose;
	private boolean readyToShoot = false;
	private Color color = null;


	public Light(OpMode opMode) {
		light = opMode.hardwareMap.get(Servo.class, "light");
		setColor(Color.OFF);
	}


	// run every single loop
	@Override
	public Command periodic() {
		return infinite(() -> {
			boolean inPosition = inPosition();

			if (inPosition && readyToShoot) {
				setColor(Color.GREEN);
			} else if (readyToShoot) {
				setColor(Color.YELLOW);
			} else if (inPosition) {
				setColor(Color.BLUE);
			} else {
				setColor(Color.RED);
			}
		});
	}


	private void setColor(Color newColor) {
		if (newColor == color) {
			return;
		}
		color = newColor;
		light.setPosition(newColor.position);
	}


	private boolean inPosition() {
		if (robotPose == null) {
			return false;
		}
		double[] polar = Utility.polarTo(robotPose, Poses.HIVE); // TODO - maybe cache this in robot
		double headingError = polar[1] - robotPose.heading();
		headingError = Math.IEEEremainder(headingError, 2 * Math.PI); // wrap to [-pi, pi]

		return polar[0] >= MIN_DISTANCE
				&& polar[0] <= MAX_DISTANCE
				&& Math.abs(Math.toDegrees(headingError)) <= HEADING_TOLERANCE;
	}


	public void updateRobotPose(Pose robotPose) {
		this.robotPose = robotPose;
	}


	public void updateReadyToShoot(boolean readyToShoot) {
		this.readyToShoot = readyToShoot;
	}


	@Override
	public Command stop() {
		return instant(() -> setColor(Color.OFF));
	}


	@Override
	public List<String> getSimpleTelemetry() {
		return List.of("Light: " + color);
	}


	@Override
	public List<String> getDetailedTelemetry() {
		return getSimpleTelemetry();
	}
}
