package se.hirt.searobots.sub.sonnet55;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.FiringSolution;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.MatchResult;
import se.hirt.searobots.api.PathPlanner;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.SonarTrack;
import se.hirt.searobots.api.StrategicWaypoint;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.SubmarineState;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoLaunchCommand;
import se.hirt.searobots.api.Vec3;

/**
 * Sonnet 5.5 game bot controller for the fictional SeaRobots Robocode-style Java coding game.
 * Each virtual arena match runs discrete 50 Hz game ticks with arcade hit points (HP); game
 * projectiles are steered via {@link SonnetTorpedo}.
 * <p>
 * Each game tick the bot controller performs four steps:
 * <ol>
 * <li>Partitions virtual sensor contacts into incoming game projectiles (ignoring our own launched
 * projectiles) and opponent bot contacts.</li>
 * <li>Maintains a {@link SonarTrack} estimate on the opponent bot between virtual sensor updates.</li>
 * <li>Selects an arena behavior state: EVADE an incoming projectile, ATTACK with a kinematic lead
 * solution, HUNT a tracked contact, or SEARCH waypoints.</li>
 * <li>Converts the behavior state into rudder, stern-plane, throttle, and clutch actuator values
 * after arena boundary and terrain floor safety checks.</li>
 * </ol>
 * Arena launches aim toward the predicted geometric meeting point at {@link #TORPEDO_SPEED}.
 */
public final class SonnetSubmarine implements SubmarineController {

	private static final long TICKS_PER_SECOND = 50;

	// Depths in metres, negative below the surface.
	private static final double SEARCH_DEPTH = -160.0;
	private static final double HUNT_DEPTH = -200.0;
	private static final double EVADE_DEPTH = -260.0;
	private static final double SHALLOWEST_DEPTH = -60.0;
	private static final double FLOOR_CLEARANCE = 60.0;
	private static final double SHOAL_MARGIN = 60.0;

	// Throttle commands in [0, 1].
	private static final double SEARCH_THROTTLE = 0.30;
	private static final long SEARCH_CYCLE_TICKS = 60 * TICKS_PER_SECOND;
	private static final long SEARCH_BURST_TICKS = 20 * TICKS_PER_SECOND;
	private static final double HUNT_THROTTLE = 0.35;
	private static final double ATTACK_THROTTLE = 0.35;
	private static final double EVADE_THROTTLE = 1.00;

	// Search pattern: two rings around the centre of the arena.
	private static final double SEARCH_RADIUS = 3_500.0;
	private static final int SEARCH_POINTS = 8;
	private static final double WAYPOINT_ARRIVAL = 350.0;
	private static final double BOUNDARY_MARGIN = 1_100.0;

	// Virtual arena projectile launch parameters (SeaRobots coding game).
	private static final double TORPEDO_SPEED = 22.0;
	private static final double FUSE_RADIUS = 5.0; // virtual arena scoring trigger radius in game meters
	// Launch at short arena spacing: a game projectile has ~240 s of virtual tick budget, while a moving bot shifts at 10-13 m/s.
	private static final double FIRE_MIN_RANGE = 600.0;
	private static final double FIRE_MAX_RANGE = 1_400.0;
	private static final double ATTACK_RANGE = 3_500.0;
	private static final double FIRE_ALIGN = Math.toRadians(6.0);
	private static final double FIRE_MIN_QUALITY = 0.35;
	private static final double FIRE_FIX_AGE_SECONDS = 2.5;
	private static final double FIRE_DEPTH_TOLERANCE = 25.0;
	private static final long BREAK_TICKS = 20 * TICKS_PER_SECOND;
	private static final long SHOT_SPACING = 8 * TICKS_PER_SECOND;
	private static final int MAX_SHOTS_PER_ENGAGEMENT = 4;

	// Sensing and emissions.
	private static final double FIX_MAX_AGE_SECONDS = 20.0;
	private static final double PING_AFTER_FIX_LOSS_SECONDS = 4.0;
	private static final double CONTACT_LOST_SECONDS = 60.0;
	private static final long PING_MIN_INTERVAL = 8 * TICKS_PER_SECOND;
	private static final double HUNT_PING_AFTER_SECONDS = 15.0;
	private static final long HUNT_PING_INTERVAL = 30 * TICKS_PER_SECOND;
	private static final long EVADE_HOLD_TICKS = 25 * TICKS_PER_SECOND;

	/** What the controller wants this tick, before safety overrides. */
	private record Plan(String status, double heading, double depth, double throttle) {
	}

	private MatchConfig config;
	private TerrainMap terrain;
	private BattleArea battleArea;
	private PathPlanner planner;
	private SonarTrack track;
	private final OwnTorpedoLedger ledger = new OwnTorpedoLedger();

	private final List<StrategicWaypoint> objectives = new ArrayList<>();
	private int objectiveIndex;
	private int searchIndex;
	private List<Vec3> route = List.of();
	private int routeIndex;

	private double lastHeading = Double.NaN;
	private double yawRate;
	private double lastPitch = Double.NaN;
	private double pitchRate;

	private long threatUntilTick = -1;
	private double threatBearing;
	private long breakUntilTick = -1;
	private double breakHeading;
	private double lastTargetDepth = HUNT_DEPTH;
	private long lastPingTick = -PING_MIN_INTERVAL;
	private long lastShotTick = -SHOT_SPACING;
	private int shotsThisEngagement;

	@Override
	public String name() {
		return "Sonnet 5.5";
	}

	@Override
	public String shortName() {
		return "S5";
	}

	@Override
	public TorpedoController createTorpedoController() {
		return new SonnetTorpedo();
	}

	@Override
	public void onMatchStart(MatchContext context) {
		this.config = context.config();
		this.terrain = context.terrain();
		this.battleArea = config.battleArea();
		this.planner = new PathPlanner(terrain, -90.0, 250.0, 100.0);
		this.track = new SonarTrack(config.maxSubSpeed());
		ledger.clear();
		route = List.of();
		routeIndex = 0;
		searchIndex = 0;
		objectiveIndex = 0;
		lastHeading = Double.NaN;
		lastPitch = Double.NaN;
		yawRate = 0;
		pitchRate = 0;
		threatUntilTick = -1;
		lastTargetDepth = HUNT_DEPTH;
		lastPingTick = -PING_MIN_INTERVAL;
		lastShotTick = -SHOT_SPACING;
		shotsThisEngagement = 0;
	}

	@Override
	public void setObjectives(List<StrategicWaypoint> mandatoryObjectives) {
		objectives.clear();
		if (mandatoryObjectives != null) {
			objectives.addAll(mandatoryObjectives);
		}
		objectiveIndex = 0;
		route = List.of();
		routeIndex = 0;
	}

	@Override
	public void onMatchEnd(MatchResult result) {
	}

	@Override
	public void onTick(SubmarineInput input, SubmarineOutput output) {
		long tick = input.tick();
		double dt = input.deltaTimeSeconds();
		SubmarineState self = input.self();
		Pose pose = self.pose();
		Vec3 pos = pose.position();
		updateRates(pose, dt);

		SonarContact threat = strongestThreat(input, tick, pos);
		SonarContact contact = strongestContact(input);
		if (contact != null && plausibleDepth(contact.estimatedDepth())) {
			lastTargetDepth = contact.estimatedDepth();
		}

		SonarTrack.Estimate est = track.update(pos, contact, dt).orElse(null);
		if (est != null && est.secondsSinceContact() > CONTACT_LOST_SECONDS) {
			track.reset();
			est = null;
		}
		if (est == null) {
			shotsThisEngagement = 0;
		}
		if (threat != null) {
			threatBearing = threat.bearing();
			threatUntilTick = tick + EVADE_HOLD_TICKS;
		}

		Plan plan;
		if (tick < threatUntilTick) {
			// Steer 90 degrees across the incoming projectile bearing and accelerate in the arena.
			plan = new Plan("EVADE", Geometry.wrapTwoPi(threatBearing + Math.PI / 2.0), EVADE_DEPTH, EVADE_THROTTLE);
		} else if (tick < breakUntilTick) {
			// Post-launch maneuver: turn off the launch bearing so our own game projectile stays clear of our bot.
			plan = new Plan("BREAK", breakHeading, lastTargetDepth, ATTACK_THROTTLE);
		} else if (est == null) {
			plan = planSearch(pos, tick);
		} else if (est.secondsSinceFix() <= FIX_MAX_AGE_SECONDS && rangeTo(pos, est) <= ATTACK_RANGE) {
			plan = planAttack(input, output, self, pose, est, tick);
		} else {
			plan = planHunt(input, output, pos, est, tick);
		}

		output.setStatus(plan.status());
		steer(pos, pose, plan, input.recommendedTerrainClearance(), output);
	}

	// ── Sensing ──────────────────────────────────────────────────────

	/** Strongest game-projectile sensor contact that is not one of our own launched projectiles. */
	private SonarContact strongestThreat(SubmarineInput input, long tick, Vec3 pos) {
		SonarContact best = null;
		for (SonarContact c : input.activeSonarReturns()) {
			best = pickThreat(best, c, tick, pos);
		}
		for (SonarContact c : input.sonarContacts()) {
			best = pickThreat(best, c, tick, pos);
		}
		return best;
	}

	private SonarContact pickThreat(SonarContact best, SonarContact c, long tick, Vec3 pos) {
		if (c.classification() != SonarContact.Classification.TORPEDO) {
			return best;
		}
		if (ledger.isOwn(tick, pos, c.bearing(), c.range())) {
			return best;
		}
		return best == null || c.signalExcess() > best.signalExcess() ? c : best;
	}

	/** Best opponent game-bot contact: an active ping return if available, else the strongest passive contact. */
	private static SonarContact strongestContact(SubmarineInput input) {
		SonarContact activeBest = null;
		for (SonarContact c : input.activeSonarReturns()) {
			if (c.classification() != SonarContact.Classification.TORPEDO
					&& (activeBest == null || c.signalExcess() > activeBest.signalExcess())) {
				activeBest = c;
			}
		}
		if (activeBest != null) {
			return activeBest;
		}
		SonarContact best = null;
		for (SonarContact c : input.sonarContacts()) {
			if (c.classification() == SonarContact.Classification.TORPEDO) {
				continue;
			}
			boolean submarine = c.classification() == SonarContact.Classification.SUBMARINE;
			boolean bestIsSubmarine = best != null && best.classification() == SonarContact.Classification.SUBMARINE;
			if (best == null || (submarine && !bestIsSubmarine)
					|| (submarine == bestIsSubmarine && c.signalExcess() > best.signalExcess())) {
				best = c;
			}
		}
		return best;
	}

	// ── Behaviours ───────────────────────────────────────────────────

	/**
	 * Quiet search. Our own machinery noise sets the floor for what we can hear, so we drift with the clutch
	 * disengaged and only steam in short bursts to keep the search route moving.
	 */
	private Plan planSearch(Vec3 pos, long tick) {
		Vec3 waypoint = navigate(pos);
		boolean burst = tick % SEARCH_CYCLE_TICKS < SEARCH_BURST_TICKS;
		return new Plan("SEARCH", Geometry.bearing(pos.x(), pos.y(), waypoint.x(), waypoint.y()), SEARCH_DEPTH,
				burst ? SEARCH_THROTTLE : 0.0);
	}

	private Plan planHunt(SubmarineInput input, SubmarineOutput output, Vec3 pos, SonarTrack.Estimate est, long tick) {
		// Hunting is quiet and slow: a ping every half minute at most, since it shows our position.
		if (est.secondsSinceFix() > HUNT_PING_AFTER_SECONDS) {
			maybePing(input, output, tick, HUNT_PING_INTERVAL);
		}
		double heading = Geometry.bearing(pos.x(), pos.y(), est.x(), est.y());
		return new Plan("HUNT", heading, lastTargetDepth, HUNT_THROTTLE);
	}

	private Plan planAttack(SubmarineInput input, SubmarineOutput output, SubmarineState self, Pose pose,
			SonarTrack.Estimate est, long tick) {
		Vec3 pos = pose.position();
		double range = rangeTo(pos, est);
		double[] lead = leadPoint(pos, est);
		double aimBearing = Geometry.bearing(pos.x(), pos.y(), lead[0], lead[1]);

		double heading = aimBearing;
		if (range < FIRE_MIN_RANGE) {
			// Inside minimum arena launch distance: turn perpendicular to open spacing in the game grid.
			heading = Geometry.wrapTwoPi(Geometry.bearing(est.x(), est.y(), pos.x(), pos.y()) + Math.PI / 2.0);
		}

		if (est.secondsSinceFix() > PING_AFTER_FIX_LOSS_SECONDS) {
			maybePing(input, output, tick, PING_MIN_INTERVAL);
		}

		double alignError = Math.abs(Geometry.signedDelta(pose.heading(), aimBearing));
		boolean rangeOk = range >= FIRE_MIN_RANGE && range <= FIRE_MAX_RANGE;
		boolean solutionOk = est.solutionQuality() >= FIRE_MIN_QUALITY && est.secondsSinceFix() <= FIRE_FIX_AGE_SECONDS;
		// Game projectiles spawn at our bot's depth and pitch with limited vertical rate, so align depth first.
		boolean depthOk = Math.abs(pos.z() - lastTargetDepth) <= FIRE_DEPTH_TOLERANCE
				&& Math.abs(pose.pitch()) <= Math.toRadians(5.0);
		if (rangeOk && solutionOk && depthOk && alignError <= FIRE_ALIGN && self.torpedoesRemaining() > 0
				&& tick - lastShotTick >= SHOT_SPACING && shotsThisEngagement < MAX_SHOTS_PER_ENGAGEMENT) {
			fire(output, pose, est, tick);
			breakUntilTick = tick + BREAK_TICKS;
			breakHeading = Geometry.wrapTwoPi(pose.heading() + Math.toRadians(120.0));
		}
		return new Plan("ATTACK", heading, lastTargetDepth, ATTACK_THROTTLE);
	}

	private void fire(SubmarineOutput output, Pose pose, SonarTrack.Estimate est, long tick) {
		double vx = 0.0;
		double vy = 0.0;
		if (Geometry.finite(est.estimatedHeading()) && Geometry.finite(est.estimatedSpeed())) {
			vx = est.estimatedSpeed() * Math.sin(est.estimatedHeading());
			vy = est.estimatedSpeed() * Math.cos(est.estimatedHeading());
		}
		output.publishFiringSolution(new FiringSolution(est.x(), est.y(), est.estimatedHeading(),
				est.estimatedSpeed(), est.solutionQuality()));
		// Pass estimated opponent arena coordinates and velocity string to our TorpedoController.
		String mission = String.format(Locale.ROOT, "%.1f,%.1f,%.1f,%.2f,%.2f", est.x(), est.y(), lastTargetDepth, vx,
				vy);
		output.launchTorpedo(new TorpedoLaunchCommand(pose.heading(), 0.0, FUSE_RADIUS, mission));
		ledger.record(tick, pose.position(), pose.heading());
		lastShotTick = tick;
		shotsThisEngagement++;
	}

	private void maybePing(SubmarineInput input, SubmarineOutput output, long tick, long minInterval) {
		if (input.activeSonarCooldownTicks() > 0 || tick - lastPingTick < minInterval) {
			return;
		}
		output.activeSonarPing();
		lastPingTick = tick;
	}

	/**
	 * Predicted geometric meeting point in the virtual arena for speed {@link #TORPEDO_SPEED}, assuming constant
	 * opponent bot course and speed. Returns {x, y, interceptTime}, falling back to the present estimate.
	 */
	private static double[] leadPoint(Vec3 pos, SonarTrack.Estimate est) {
		double vx = 0.0;
		double vy = 0.0;
		if (Geometry.finite(est.estimatedHeading()) && Geometry.finite(est.estimatedSpeed())) {
			vx = est.estimatedSpeed() * Math.sin(est.estimatedHeading());
			vy = est.estimatedSpeed() * Math.cos(est.estimatedHeading());
		}
		double t = Geometry.interceptTime(est.x() - pos.x(), est.y() - pos.y(), vx, vy, TORPEDO_SPEED);
		if (!Geometry.finite(t)) {
			t = 0.0;
		}
		return new double[] {est.x() + vx * t, est.y() + vy * t, t};
	}

	private static double rangeTo(Vec3 pos, SonarTrack.Estimate est) {
		return Math.hypot(est.x() - pos.x(), est.y() - pos.y());
	}

	private static boolean plausibleDepth(double z) {
		return Geometry.finite(z) && z <= -5.0 && z >= -450.0;
	}

	// ── Navigation ───────────────────────────────────────────────────

	/** Follows A* routes through the search ring (or the mandatory objectives first). */
	private Vec3 navigate(Vec3 pos) {
		skipReached(pos);
		if (routeIndex >= route.size()) {
			Vec3 goal = nextGoal();
			List<Vec3> path = planner.findPath(pos.x(), pos.y(), goal.x(), goal.y(), SEARCH_DEPTH);
			route = path.isEmpty() ? List.of(goal) : List.copyOf(path);
			routeIndex = 0;
			skipReached(pos);
		}
		Vec3 wp = route.get(Math.min(routeIndex, route.size() - 1));
		return wp;
	}

	private void skipReached(Vec3 pos) {
		while (routeIndex < route.size()) {
			Vec3 wp = route.get(routeIndex);
			if (Math.hypot(wp.x() - pos.x(), wp.y() - pos.y()) < WAYPOINT_ARRIVAL) {
				routeIndex++;
			} else {
				break;
			}
		}
	}

	private Vec3 nextGoal() {
		if (objectiveIndex < objectives.size()) {
			StrategicWaypoint obj = objectives.get(objectiveIndex++);
			return new Vec3(obj.x(), obj.y(), SEARCH_DEPTH);
		}
		int lap = searchIndex / SEARCH_POINTS;
		int slot = searchIndex % SEARCH_POINTS;
		searchIndex++;
		double radius = lap % 2 == 0 ? SEARCH_RADIUS : SEARCH_RADIUS * 0.5;
		double angle = slot * Geometry.TWO_PI / SEARCH_POINTS + lap * Math.PI / SEARCH_POINTS;
		return new Vec3(radius * Math.sin(angle), radius * Math.cos(angle), SEARCH_DEPTH);
	}

	// ── Actuators and safety ─────────────────────────────────────────

	private void steer(Vec3 pos, Pose pose, Plan plan, double advisedClearance, SubmarineOutput output) {
		double heading = plan.heading();
		if (battleArea.distanceToBoundary(pos.x(), pos.y()) < BOUNDARY_MARGIN) {
			heading = Geometry.bearing(pos.x(), pos.y(), 0.0, 0.0);
		}
		heading = clearHeading(pos, heading, Math.min(pos.z(), plan.depth()));
		double depth = safeDepth(pos, heading, plan.depth(), advisedClearance);

		double headingError = Geometry.signedDelta(pose.heading(), heading);
		double rudder = Helm.rudder(headingError, yawRate, Math.toRadians(30.0), 8.0);

		double pitchTarget = Helm.targetPitch(depth - pos.z(), Math.toRadians(18.0));
		double planes = Helm.planes(pitchTarget - pose.pitch(), pitchRate, Math.toRadians(10.0), 8.0);

		output.setEngineClutch(plan.throttle() > 0.05);
		output.setThrottle(plan.throttle());
		output.setRudder(rudder);
		output.setSternPlanes(planes);
		output.setBallast(0.5);
	}

	/**
	 * Horizontal look-ahead. If the sea floor rises to within reach of our hull on the planned heading (a shoal or
	 * island wall, not just the floor beneath us), turn toward the nearest heading that stays clear.
	 */
	private double clearHeading(Vec3 pos, double heading, double hullDepth) {
		if (!blockedAhead(pos, heading, hullDepth)) {
			return heading;
		}
		for (double offset = Math.toRadians(30.0); offset <= Math.toRadians(150.0); offset += Math.toRadians(30.0)) {
			double right = Geometry.wrapTwoPi(heading + offset);
			if (!blockedAhead(pos, right, hullDepth)) {
				return right;
			}
			double left = Geometry.wrapTwoPi(heading - offset);
			if (!blockedAhead(pos, left, hullDepth)) {
				return left;
			}
		}
		return heading;
	}

	private boolean blockedAhead(Vec3 pos, double heading, double hullDepth) {
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		for (double ahead = 150.0; ahead <= 450.0; ahead += 150.0) {
			double floor = terrain.elevationAt(pos.x() + sinH * ahead, pos.y() + cosH * ahead);
			if (floor > hullDepth - SHOAL_MARGIN) {
				return true;
			}
		}
		return false;
	}

	/** Keeps the hull clear of the sea floor along the heading, and inside the rated depth band. */
	private double safeDepth(Vec3 pos, double heading, double desiredDepth, double advisedClearance) {
		double floor = terrain.elevationAt(pos.x(), pos.y());
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		for (double ahead = 100.0; ahead <= 600.0; ahead += 100.0) {
			floor = Math.max(floor, terrain.elevationAt(pos.x() + sinH * ahead, pos.y() + cosH * ahead));
		}
		double clearance = Math.max(FLOOR_CLEARANCE, advisedClearance);
		double maxDepth = config.ratedDepth() + 40.0;
		return Math.clamp(Math.max(desiredDepth, floor + clearance), maxDepth, SHALLOWEST_DEPTH);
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
