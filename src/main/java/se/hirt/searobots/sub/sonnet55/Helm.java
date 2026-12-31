package se.hirt.searobots.sub.sonnet55;

/**
 * Proportional-derivative steering helpers shared by the game bot and its virtual game projectiles
 * in the fictional SeaRobots Java coding game. Each returns a normalized control value in [-1, 1]
 * (or a target pitch angle in radians).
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
