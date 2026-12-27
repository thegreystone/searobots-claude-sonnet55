package se.hirt.searobots.sub.sonnet55;

/**
 * Plane geometry helpers for the fictional SeaRobots Robocode-style Java coding game. Bearings are
 * radians clockwise from north (+Y), so a bearing {@code b} points along {@code (sin b, cos b)} in
 * virtual arena (x, y) coordinates.
 */
final class Geometry {

	static final double TWO_PI = 2.0 * Math.PI;

	private Geometry() {
	}

	/** Wraps an angle into [0, 2pi). */
	static double wrapTwoPi(double angle) {
		double a = angle % TWO_PI;
		return a < 0 ? a + TWO_PI : a;
	}

	/** Signed shortest rotation from {@code reference} to {@code target}, in (-pi, pi]. */
	static double signedDelta(double reference, double target) {
		double d = wrapTwoPi(target - reference);
		return d > Math.PI ? d - TWO_PI : d;
	}

	/** Bearing from {@code (fx, fy)} to {@code (tx, ty)}. */
	static double bearing(double fx, double fy, double tx, double ty) {
		return wrapTwoPi(Math.atan2(tx - fx, ty - fy));
	}

	static boolean finite(double value) {
		return !Double.isNaN(value) && !Double.isInfinite(value);
	}

	/**
	 * Smallest positive time {@code t} at which a game projectile of speed {@code shotSpeed}, starting at
	 * the origin, reaches a moving arena point starting at {@code (dx, dy)} with velocity {@code (vx, vy)}.
	 * Solves {@code |d + v t| = s t}. Returns NaN when no geometric solution exists.
	 */
	static double interceptTime(double dx, double dy, double vx, double vy, double shotSpeed) {
		double a = vx * vx + vy * vy - shotSpeed * shotSpeed;
		double b = 2.0 * (dx * vx + dy * vy);
		double c = dx * dx + dy * dy;
		if (Math.abs(a) < 1e-9) {
			return b < 0 ? -c / b : Double.NaN;
		}
		double disc = b * b - 4.0 * a * c;
		if (disc < 0) {
			return Double.NaN;
		}
		double sq = Math.sqrt(disc);
		double t1 = (-b - sq) / (2.0 * a);
		double t2 = (-b + sq) / (2.0 * a);
		double best = Double.NaN;
		if (t1 > 0) {
			best = t1;
		}
		if (t2 > 0 && (Double.isNaN(best) || t2 < best)) {
			best = t2;
		}
		return best;
	}
}
