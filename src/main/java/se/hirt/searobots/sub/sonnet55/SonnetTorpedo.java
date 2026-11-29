package se.hirt.searobots.sub.sonnet55;

import java.util.List;

import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoInput;
import se.hirt.searobots.api.TorpedoLaunchContext;
import se.hirt.searobots.api.TorpedoOutput;
import se.hirt.searobots.api.Vec3;

/**
 * Sonnet 5.5 torpedo. The fish knows only what the launch gave it: a target position and velocity.
 * It has no friend-or-foe identification, so the loudest return is not necessarily the enemy (our
 * own submarine is usually louder than a quiet target). Each tick it:
 * <ol>
 * <li>Predicts where the target should be, from the last fix and its estimated course.</li>
 * <li>Accepts only sonar contacts that fall inside a gate around that prediction. The gate widens
 * the longer the fish has been without a fix.</li>
 * <li>Leads that point by the time it needs to get there at its own speed.</li>
 * <li>Pings only once the target is inside {@link #ACTIVE_RANGE}, so it stays quiet on transit.</li>
 * <li>Steers with the same proportional-derivative helm as the submarine, keeping clear of the sea
 * floor.</li>
 * </ol>
 */
public final class SonnetTorpedo implements TorpedoController {

	private static final double ACTIVE_RANGE = 2_500.0;
	private static final double LEAD_SPEED = 22.0;
	/** Lead factor on the target velocity. Velocity from one-second ping differences is too noisy to lead with. */
	private static final double LEAD_GAIN = 0.0;
	private static final double GATE_RADIUS = 1_000.0;
	private static final double GATE_GROWTH_PER_SECOND = 8.0;
	private static final double GATE_MAX = 1_500.0;
	private static final double CLOSE_PASS_RANGE = 150.0;
	private static final double PULLING_AWAY_RANGE = 40.0;
	private static final double MAX_PREDICTION_SECONDS = 60.0;
	private static final double FLOOR_CLEARANCE = 35.0;
	private static final double MAX_DEPTH = -350.0;
	private static final double SHALLOWEST_DEPTH = -12.0;
	private static final double DEFAULT_DEPTH = -150.0;
	private static final double MAX_TARGET_SPEED = 25.0;
	private static final double NAV_GAIN = 3.0;
	private static final double HEADING_GAIN = 2.5;
	private static final double RATE_GAIN = 6.0;

	private TerrainMap terrain;
	private boolean hasAim;
	private double referenceX;
	private double referenceY;
	private double referenceZ = DEFAULT_DEPTH;
	private double referenceVx;
	private double referenceVy;
	private long referenceTick = -1;
	/** Previous active-return position, used to difference successive returns into a velocity. */
	private double activeX;
	private double activeY;
	private long activeTick = -1;

	private double lastHeading = Double.NaN;
	private double lastPitch = Double.NaN;
	private double yawRate;
	private double pitchRate;

	// Proportional navigation state, from the bearing to the target in successive active returns.
	private double lastBearing = Double.NaN;
	private long lastBearingTick = -1;
	private double losRate;
	private boolean losValid;
	private long lastActiveTick = -1000;
	private double closestRange = Double.POSITIVE_INFINITY;

	@Override
	public void onLaunch(TorpedoLaunchContext context) {
		this.terrain = context.terrain();
		parseMission(context.missionData());
	}

	@Override
	public void onTick(TorpedoInput input, TorpedoOutput output) {
		output.setThrottle(1.0);
		Pose self = input.self();
		Vec3 pos = self.position();
		long tick = input.tick();
		updateRates(self, input.deltaTimeSeconds());
		if (referenceTick < 0) {
			referenceTick = tick;
		}

		double[] aim = predictedAim(tick);
		double distance = Math.hypot(aim[0] - pos.x(), aim[1] - pos.y());
		double gate = Math.min(GATE_MAX, GATE_RADIUS + GATE_GROWTH_PER_SECOND * secondsSince(tick));

		// Active returns are accurate (range, bearing, depth) and give us our own velocity estimate.
		// Gate active returns too: our own submarine is often the nearest, strongest echo at launch.
		SonarContact activeFix = gatedContact(input.activeSonarReturns(), pos, aim, gate);
		boolean activeNow = activeFix != null && activeFix.range() > 0;
		if (activeNow) {
			// Once we have been close and are now pulling away, the run is over. Going off here stops a
			// fish from circling back onto the submarine that launched it.
			if (activeFix.range() < CLOSE_PASS_RANGE) {
				closestRange = Math.min(closestRange, activeFix.range());
			} else if (closestRange < CLOSE_PASS_RANGE && activeFix.range() > closestRange + PULLING_AWAY_RANGE) {
				output.detonate();
				return;
			}
			adoptActiveFix(pos, activeFix, tick);
			updateLineOfSightRate(activeFix.bearing(), tick);
			lastActiveTick = tick;
		} else {
			SonarContact passive = gatedContact(input.sonarContacts(), pos, aim, gate);
			if (passive != null) {
				adoptPassiveFix(pos, passive, tick);
			}
		}
		aim = predictedAim(tick);
		distance = Math.hypot(aim[0] - pos.x(), aim[1] - pos.y());

		if (hasAim && distance < ACTIVE_RANGE && input.activeSonarCooldownTicks() == 0) {
			output.activeSonarPing();
		}

		// Pure pursuit on the predicted meeting point: lead by the time we need to reach it.
		double leadTime = LEAD_GAIN * distance / LEAD_SPEED;
		double leadX = aim[0] + referenceVx * leadTime;
		double leadY = aim[1] + referenceVy * leadTime;
		output.publishTarget(leadX, leadY, referenceZ);

		double rudder;
		if (activeNow && losValid && tick - lastActiveTick <= 3 * 50) {
			// Proportional navigation: turn so the line of sight to the target stops rotating. That
			// steers a collision course without needing the target's velocity.
			double desiredYawRate = NAV_GAIN * losRate;
			rudder = Math.clamp(HEADING_GAIN * Geometry.signedDelta(self.heading(), activeFix.bearing())
					+ RATE_GAIN * (desiredYawRate - yawRate), -1.0, 1.0);
		} else {
			double desiredHeading = Geometry.bearing(pos.x(), pos.y(), leadX, leadY);
			rudder = Helm.rudder(Geometry.signedDelta(self.heading(), desiredHeading), yawRate,
					Math.toRadians(25.0), 6.0);
		}

		double depth = safeDepth(pos, self.heading(), referenceZ);
		double pitchTarget = Helm.targetPitch(depth - pos.z(), Math.toRadians(35.0));
		double planes = Helm.planes(pitchTarget - self.pitch(), pitchRate, Math.toRadians(15.0), 6.0);

		output.setRudder(rudder);
		output.setSternPlanes(planes);
	}

	/** Smooths the bearing rate of the target from successive active returns, at least 0.2 s apart. */
	private void updateLineOfSightRate(double bearing, long tick) {
		if (lastBearingTick < 0) {
			lastBearing = bearing;
			lastBearingTick = tick;
			return;
		}
		if (tick - lastBearingTick < 10) {
			return;
		}
		double dt = (tick - lastBearingTick) / 50.0;
		double rate = Geometry.signedDelta(lastBearing, bearing) / dt;
		losRate = losValid ? 0.6 * losRate + 0.4 * rate : rate;
		losValid = true;
		lastBearing = bearing;
		lastBearingTick = tick;
	}

	/** Predicted target position {x, y} at {@code tick}, extrapolated from the last reference fix. */
	private double[] predictedAim(long tick) {
		double dt = secondsSince(tick);
		return new double[] {referenceX + referenceVx * dt, referenceY + referenceVy * dt};
	}

	private double secondsSince(long tick) {
		if (referenceTick < 0) {
			return 0.0;
		}
		return Math.min(MAX_PREDICTION_SECONDS, Math.max(0.0, (tick - referenceTick) / 50.0));
	}

	/** Strongest non-torpedo contact whose position lies inside the gate around the predicted aim. */
	private SonarContact gatedContact(List<SonarContact> contacts, Vec3 pos, double[] aim, double gate) {
		double distanceToAim = Math.hypot(aim[0] - pos.x(), aim[1] - pos.y());
		SonarContact best = null;
		for (SonarContact c : contacts) {
			if (c.classification() == SonarContact.Classification.TORPEDO) {
				continue;
			}
			if (c.range() > 0) {
				double cx = pos.x() + Math.sin(c.bearing()) * c.range();
				double cy = pos.y() + Math.cos(c.bearing()) * c.range();
				if (Math.hypot(cx - aim[0], cy - aim[1]) > gate) {
					continue;
				}
			} else {
				// Bearing only: accept it if it points at the gate from where we are.
				double toAim = Geometry.bearing(pos.x(), pos.y(), aim[0], aim[1]);
				double halfWidth = distanceToAim > 0 ? Math.atan2(gate, distanceToAim) : Math.PI;
				if (Math.abs(Geometry.signedDelta(toAim, c.bearing())) > halfWidth) {
					continue;
				}
			}
			if (best == null || c.signalExcess() > best.signalExcess()) {
				best = c;
			}
		}
		return best;
	}

	/**
	 * An active return gives range, bearing and depth. Two returns a second or more apart also give
	 * the target's velocity over the ground, which is better than the passive tonal estimate.
	 */
	private void adoptActiveFix(Vec3 pos, SonarContact c, long tick) {
		double x = pos.x() + Math.sin(c.bearing()) * c.range();
		double y = pos.y() + Math.cos(c.bearing()) * c.range();
		if (activeTick >= 0 && tick - activeTick >= 25) {
			double dt = (tick - activeTick) / 50.0;
			double mvx = (x - activeX) / dt;
			double mvy = (y - activeY) / dt;
			if (Math.hypot(mvx, mvy) <= MAX_TARGET_SPEED) {
				referenceVx = 0.5 * referenceVx + 0.5 * mvx;
				referenceVy = 0.5 * referenceVy + 0.5 * mvy;
			}
			activeX = x;
			activeY = y;
			activeTick = tick;
		} else if (activeTick < 0) {
			activeX = x;
			activeY = y;
			activeTick = tick;
		}
		referenceX = x;
		referenceY = y;
		if (plausibleDepth(c.estimatedDepth())) {
			referenceZ = c.estimatedDepth();
		}
		referenceTick = tick;
		hasAim = true;
	}

	/** Passive contact with an uncertain range, or a bearing only. Used when no active return is available. */
	private void adoptPassiveFix(Vec3 pos, SonarContact c, long tick) {
		if (c.range() > 0) {
			referenceX = pos.x() + Math.sin(c.bearing()) * c.range();
			referenceY = pos.y() + Math.cos(c.bearing()) * c.range();
		} else {
			// Bearing only: keep the old range guess, just move the reference onto the bearing line.
			double keep = Math.max(ACTIVE_RANGE, Math.hypot(referenceX - pos.x(), referenceY - pos.y()));
			referenceX = pos.x() + Math.sin(c.bearing()) * keep;
			referenceY = pos.y() + Math.cos(c.bearing()) * keep;
		}
		if (Geometry.finite(c.estimatedHeading()) && Geometry.finite(c.estimatedSpeed()) && activeTick < 0) {
			referenceVx = c.estimatedSpeed() * Math.sin(c.estimatedHeading());
			referenceVy = c.estimatedSpeed() * Math.cos(c.estimatedHeading());
		}
		referenceTick = tick;
		hasAim = true;
	}

	private void parseMission(String data) {
		if (data == null || data.isBlank()) {
			return;
		}
		String[] parts = data.split(",");
		if (parts.length < 2) {
			return;
		}
		try {
			double x = Double.parseDouble(parts[0].trim());
			double y = Double.parseDouble(parts[1].trim());
			if (!Geometry.finite(x) || !Geometry.finite(y)) {
				return;
			}
			referenceX = x;
			referenceY = y;
			hasAim = true;
			if (parts.length >= 3) {
				double z = Double.parseDouble(parts[2].trim());
				if (plausibleDepth(z)) {
					referenceZ = z;
				}
			}
			if (parts.length >= 5) {
				double vx = Double.parseDouble(parts[3].trim());
				double vy = Double.parseDouble(parts[4].trim());
				if (Geometry.finite(vx) && Geometry.finite(vy)) {
					referenceVx = vx;
					referenceVy = vy;
				}
			}
		} catch (NumberFormatException ignored) {
			hasAim = false;
		}
	}

	private static boolean plausibleDepth(double z) {
		return Geometry.finite(z) && z <= -5.0 && z >= -450.0;
	}

	/** Keeps the fish above the sea floor along its heading. */
	private double safeDepth(Vec3 pos, double heading, double desiredDepth) {
		if (terrain == null) {
			return Math.min(desiredDepth, SHALLOWEST_DEPTH);
		}
		double floor = terrain.elevationAt(pos.x(), pos.y());
		floor = Math.max(floor, terrain.elevationAt(pos.x() + Math.sin(heading) * 150.0,
				pos.y() + Math.cos(heading) * 150.0));
		return Math.clamp(Math.max(desiredDepth, floor + FLOOR_CLEARANCE), MAX_DEPTH, SHALLOWEST_DEPTH);
	}

	private void updateRates(Pose pose, double dt) {
		if (dt <= 0) {
			return;
		}
		if (!Double.isNaN(lastHeading)) {
			yawRate = 0.7 * yawRate + 0.3 * Geometry.signedDelta(lastHeading, pose.heading()) / dt;
		}
		if (!Double.isNaN(lastPitch)) {
			pitchRate = 0.7 * pitchRate + 0.3 * (pose.pitch() - lastPitch) / dt;
		}
		lastHeading = pose.heading();
		lastPitch = pose.pitch();
	}
}
