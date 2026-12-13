package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;

import java.util.Collections;
import java.util.List;

public interface Subsystem {
	// constructor should have param (OpMode opMode) and init hardware

	Command stop();

	default Command periodic() {
		return null;
	}

	default List<String> getSimpleTelemetry() {
		return Collections.emptyList();
	}

	default List<String> getDetailedTelemetry() {
		return Collections.emptyList();
	}
}
