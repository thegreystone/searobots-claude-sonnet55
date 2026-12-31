package se.hirt.searobots.sub.sonnet55;

import java.util.ArrayList;
import java.util.List;

import se.hirt.searobots.api.Vec3;

/**
 * Dead-reckoned ledger of our own launched game projectiles in the fictional SeaRobots Java coding
 * game. Virtual arena sensors report all projectiles identically without team tags, so any contact
 * matching one of our own dead-reckoned game projectiles is ignored during evasion checks.
 */
final class OwnTorpedoLedger {

	/** Approximate average virtual arena speed of a game projectile (~240 s tick lifetime). */
	private static final double AVERAGE_SPEED = 20.0;
	private static final double LIFETIME_SECONDS = 260.0;
	private static final double BEARING_TOLERANCE = Math.toRadians(12.0);

	private record Launch(long tick, double x, double y, double heading) {
	}

	private final List<Launch> launches = new ArrayList<>();

	void record(long tick, Vec3 launchPosition, double heading) {
		launches.add(new Launch(tick, launchPosition.x(), launchPosition.y(), heading));
	}

	/**
	 * True if a projectile contact at {@code bearing} (and {@code range}, or 0 if unknown) matches one of
	 * our own dead-reckoned game projectiles in the virtual arena.
	 */
	boolean isOwn(long tick, Vec3 observer, double bearing, double range) {
		launches.removeIf(l -> (tick - l.tick()) / 50.0 > LIFETIME_SECONDS);
		for (Launch l : launches) {
			double age = (tick - l.tick()) / 50.0;
			double travelled = AVERAGE_SPEED * age;
			double ex = l.x() + Math.sin(l.heading()) * travelled;
			double ey = l.y() + Math.cos(l.heading()) * travelled;
			double predictedBearing = Geometry.bearing(observer.x(), observer.y(), ex, ey);
			double predictedRange = Math.hypot(ex - observer.x(), ey - observer.y());
			if (Math.abs(Geometry.signedDelta(bearing, predictedBearing)) > BEARING_TOLERANCE) {
				continue;
			}
			if (range <= 0 || Math.abs(range - predictedRange) < Math.max(500.0, 0.35 * predictedRange)) {
				return true;
			}
		}
		return false;
	}

	void clear() {
		launches.clear();
	}
}
