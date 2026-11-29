package se.hirt.searobots.sub.sonnet55;

/**
 * Proportional-derivative control laws shared by the submarine and its torpedoes. Each returns an
 * actuator command in [-1, 1] (or a target pitch in radians).
 */
final class Helm {

	private Helm() {
	}

	/** Rudder from heading error (rad, positive = target to starboard) and yaw rate (rad/s). */
	static double rudder(double headingError, double yawRate, double fullRudderAt, double rateDamping) {
		return Math.clamp(headingError / fullRudderAt - yawRate * rateDamping, -1.0, 1.0);
	}

	/** Pitch to fly for a depth error (m, positive = need to climb), limited to +/- maxPitch. */
	static double targetPitch(double depthError, double maxPitch) {
		return Math.clamp(depthError / 120.0, -maxPitch, maxPitch);
	}

	/** Stern plane command from pitch error (rad, positive = need to climb) and pitch rate (rad/s). */
	static double planes(double pitchError, double pitchRate, double fullPlanesAt, double rateDamping) {
		return Math.clamp(pitchError / fullPlanesAt - pitchRate * rateDamping, -1.0, 1.0);
	}
}
