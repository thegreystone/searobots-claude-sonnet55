package se.hirt.searobots.sub.sonnet55.lab;

import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.engine.HullGeometry;
import se.hirt.searobots.engine.SimulationListener;
import se.hirt.searobots.engine.SubmarineSnapshot;
import se.hirt.searobots.engine.TorpedoSnapshot;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Consumer;

/**
 * Ground-truth telemetry for one match: torpedo lifecycles, damage attribution and (optionally) a
 * readable timeline. Slot indices are engine submarine ids (0 and 1).
 */
final class GameRecorder implements SimulationListener {

	static final class TorpedoLog {
		final int id;
		final int owner;
		long firstTick;
		double rangeAtLaunch;
		double offBoresightAtLaunch;
		double targetSpeedAtLaunch;
		double minEnemyDist = Double.MAX_VALUE;
		long minEnemyTick;
		double minOwnDist = Double.MAX_VALUE;
		long endTick = -1;
		boolean detonated;
		double detonationEnemyDist = Double.NaN;
		double detonationOwnDist = Double.NaN;
		int damageToEnemy;
		int damageToOwner;
		double fuelAtEnd;
		double speedAtEnd;
		Vec3 endPos;
		String lastPhase = "";
		final StringBuilder phases = new StringBuilder();
		boolean enemyAliveAtLaunch;

		TorpedoLog(int id, int owner) {
			this.id = id;
			this.owner = owner;
		}
	}

	static final class DamageEvent {
		final long tick;
		final int victim;
		final int amount;
		final String cause;

		DamageEvent(long tick, int victim, int amount, String cause) {
			this.tick = tick;
			this.victim = victim;
			this.amount = amount;
			this.cause = cause;
		}
	}

	final Map<Integer, TorpedoLog> torpedoes = new LinkedHashMap<>();
	final List<DamageEvent> damage = new ArrayList<>();
	private final int[] lastHp = {-1, -1};
	private final boolean[] lastForfeit = new boolean[2];
	private final String[] lastStatus = {"", ""};
	final String[] deathCause = {"", ""};
	final long[] deathTick = {-1, -1};
	/** By slot: whether torpedo guidance diagnostics may be read; see {@link Lab#isOwnSub}. */
	private final boolean[] ownSub;
	private final Consumer<String> trace;
	private final int traceEveryTicks;
	private final long traceFrom;
	private final long traceTo;
	private final boolean traceStatusChanges;
	private final Map<Integer, Boolean> reportedEnd = new HashMap<>();
	long lastTick;
	double closestSubDistance = Double.MAX_VALUE;
	final Map<String, Long>[] statusTicks;

	@SuppressWarnings("unchecked")
	GameRecorder(boolean[] ownSub, Consumer<String> trace, int traceEverySeconds, long traceFrom, long traceTo,
			boolean traceStatusChanges) {
		this.ownSub = ownSub.clone();
		this.trace = trace;
		this.traceEveryTicks = Math.max(1, traceEverySeconds * 50);
		this.traceFrom = traceFrom;
		this.traceTo = traceTo;
		this.traceStatusChanges = traceStatusChanges;
		this.statusTicks = new Map[] {new HashMap<String, Long>(), new HashMap<String, Long>()};
	}

	@Override
	public void onTick(long tick, List<SubmarineSnapshot> subs, List<TorpedoSnapshot> torps) {
		lastTick = tick;
		boolean tracing = trace != null && tick >= traceFrom && tick <= traceTo;
		SubmarineSnapshot a = subs.get(0);
		SubmarineSnapshot b = subs.size() > 1 ? subs.get(1) : null;
		if (b != null && a.hp() > 0 && b.hp() > 0) {
			closestSubDistance = Math.min(closestSubDistance, a.pose().position().distanceTo(b.pose().position()));
		}

		var detonatedThisTick = new ArrayList<TorpedoLog>();
		for (TorpedoSnapshot t : torps) {
			TorpedoLog log = torpedoes.get(t.id());
			SubmarineSnapshot own = subs.get(t.ownerId());
			SubmarineSnapshot enemy = subs.size() > 1 ? subs.get(1 - t.ownerId()) : null;
			if (log == null) {
				log = new TorpedoLog(t.id(), t.ownerId());
				log.firstTick = tick;
				if (enemy != null) {
					var d = enemy.pose().position().subtract(own.pose().position());
					log.rangeAtLaunch = d.length();
					double brg = Math.atan2(d.x(), d.y());
					log.offBoresightAtLaunch = Math.toDegrees(angle(brg - own.pose().heading()));
					log.targetSpeedAtLaunch = enemy.speed();
					log.enemyAliveAtLaunch = enemy.hp() > 0;
				}
				torpedoes.put(t.id(), log);
				if (tracing) {
					trace.accept(String.format("%7.1fs  LAUNCH torp %d by S%d  range=%.0f offBore=%.0f deg", tick / 50.0,
							t.id(), t.ownerId(), log.rangeAtLaunch, log.offBoresightAtLaunch));
				}
			}
			if (log.endTick >= 0) {
				continue;
			}
			Vec3 bow = bow(t);
			if (enemy != null) {
				double d = HullGeometry.distanceToHull(bow, enemy);
				if (enemy.hp() > 0 && d < log.minEnemyDist) {
					log.minEnemyDist = d;
					log.minEnemyTick = tick;
				}
			}
			if (tick - log.firstTick > 250 && own.hp() > 0) {
				log.minOwnDist = Math.min(log.minOwnDist, HullGeometry.distanceToHull(bow, own));
			}
			String phase = !ownSub[t.ownerId()] || t.diagPhase() == null ? "" : t.diagPhase();
			if (!phase.isEmpty() && !phase.equals(log.lastPhase)) {
				if (log.phases.length() < 400) {
					log.phases.append(phase).append('@').append((tick - log.firstTick) / 50).append(' ');
				}
				log.lastPhase = phase;
			}
			if (!t.alive() || t.detonated()) {
				log.endTick = tick;
				log.detonated = t.detonated();
				log.fuelAtEnd = t.fuelRemaining();
				log.speedAtEnd = t.speed();
				log.endPos = t.pose().position();
				if (t.detonated()) {
					if (enemy != null) {
						log.detonationEnemyDist = HullGeometry.distanceToHull(bow, enemy);
					}
					log.detonationOwnDist = HullGeometry.distanceToHull(bow, own);
					detonatedThisTick.add(log);
				}
			}
		}
		// Torpedoes that vanished without a final snapshot (should not happen, but be safe)

		for (int i = 0; i < subs.size() && i < 2; i++) {
			SubmarineSnapshot s = subs.get(i);
			if (lastHp[i] >= 0 && s.hp() < lastHp[i]) {
				int amount = lastHp[i] - s.hp();
				String cause = null;
				TorpedoLog nearest = null;
				double best = Double.MAX_VALUE;
				for (TorpedoLog l : detonatedThisTick) {
					double d = HullGeometry.distanceToHull(l.endPos, s);
					if (d < best) {
						best = d;
						nearest = l;
					}
				}
				if (nearest != null && best < 80) {
					cause = nearest.owner == i ? "OWN-TORPEDO" : "ENEMY-TORPEDO";
					if (nearest.owner == i) {
						nearest.damageToOwner += amount;
					} else {
						nearest.damageToEnemy += amount;
					}
				} else {
					double depth = -s.pose().position().z();
					cause = depth > 400 ? "PRESSURE" : "COLLISION";
				}
				// Merge continuous grounding / pressure damage into one event per second
				if (!damage.isEmpty()) {
					DamageEvent prev = damage.getLast();
					if (prev.victim == i && prev.cause.equals(cause) && tick - prev.tick < 50
							&& !cause.endsWith("TORPEDO")) {
						damage.set(damage.size() - 1, new DamageEvent(tick, i, prev.amount + amount, cause));
					} else {
						damage.add(new DamageEvent(tick, i, amount, cause));
					}
				} else {
					damage.add(new DamageEvent(tick, i, amount, cause));
				}
				if (s.hp() <= 0 && deathTick[i] < 0) {
					deathTick[i] = tick;
					deathCause[i] = cause;
				}
				if (tracing && (cause.endsWith("TORPEDO") || s.hp() <= 0 || amount > 3)) {
					trace.accept(String.format("%7.1fs  DAMAGE S%d -%d hp=%d cause=%s", tick / 50.0, i, amount, s.hp(),
							cause));
				}
			}
			lastHp[i] = s.hp();
			if (s.forfeited() && !lastForfeit[i]) {
				lastForfeit[i] = true;
				deathTick[i] = tick;
				deathCause[i] = "FORFEIT";
				if (tracing) {
					trace.accept(String.format("%7.1fs  FORFEIT S%d", tick / 50.0, i));
				}
			}
			String status = s.status() == null ? "" : s.status();
			statusTicks[i].merge(statusKey(status), 1L, Long::sum);
			if (tracing && traceStatusChanges && !statusKey(status).equals(statusKey(lastStatus[i]))) {
				trace.accept(String.format("%7.1fs  S%d status: %s", tick / 50.0, i, status));
			}
			lastStatus[i] = status;
		}

		if (tracing) {
			for (TorpedoLog l : detonatedThisTick) {
				trace.accept(String.format(
						"%7.1fs  DETONATE torp %d (S%d) enemyHull=%.1f ownHull=%.1f minEnemy=%.1f dmgEnemy=%d dmgOwn=%d phases=[%s]",
						tick / 50.0, l.id, l.owner, l.detonationEnemyDist, l.detonationOwnDist, l.minEnemyDist,
						l.damageToEnemy, l.damageToOwner, l.phases));
			}
		}
		for (TorpedoLog l : torpedoes.values()) {
			if (l.endTick >= 0 && !reportedEnd.containsKey(l.id)) {
				reportedEnd.put(l.id, true);
				if (tracing && !l.detonated) {
					trace.accept(String.format("%7.1fs  LOST torp %d (S%d) fuel=%.0f speed=%.1f minEnemy=%.1f phases=[%s]",
							tick / 50.0, l.id, l.owner, l.fuelAtEnd, l.speedAtEnd, l.minEnemyDist, l.phases));
				}
			}
		}

		if (tracing && tick % traceEveryTicks == 0) {
			var sb = new StringBuilder(String.format("%7.1fs ", tick / 50.0));
			for (int i = 0; i < subs.size() && i < 2; i++) {
				SubmarineSnapshot s = subs.get(i);
				var p = s.pose().position();
				sb.append(String.format(" | S%d (%5.0f,%5.0f) z=%4.0f h=%3.0f v=%4.1f SL=%3.0f hp=%4d T=%d [%s]", i, p.x(),
						p.y(), p.z(), Math.toDegrees(s.pose().heading()), s.speed(), s.sourceLevelDb(), s.hp(),
						s.torpedoesRemaining(), status(s)));
			}
			if (b != null) {
				sb.append(String.format(" | d=%.0f", a.pose().position().distanceTo(b.pose().position())));
			}
			trace.accept(sb.toString());
			for (TorpedoSnapshot t : torps) {
				if (!t.alive()) {
					continue;
				}
				var p = t.pose().position();
				SubmarineSnapshot enemy = subs.get(1 - t.ownerId());
				String diagnostics = "";
				if (ownSub[t.ownerId()]) {
					double est = Double.isNaN(t.diagEstX()) ? Double.NaN
							: Math.hypot(t.diagEstX() - enemy.pose().position().x(),
									t.diagEstY() - enemy.pose().position().y());
					diagnostics = String.format(" estErr=%.0f %s", est, t.diagPhase());
				}
				trace.accept(String.format(
						"            torp %d S%d (%5.0f,%5.0f) z=%4.0f h=%3.0f v=%4.1f fuel=%3.0f distEnemy=%.0f%s%s",
						t.id(), t.ownerId(), p.x(), p.y(), p.z(), Math.toDegrees(t.pose().heading()), t.speed(),
						t.fuelRemaining(), p.distanceTo(enemy.pose().position()), diagnostics,
						t.pingRequested() ? " ping" : ""));
			}
		}
	}

	private static String status(SubmarineSnapshot s) {
		return s.status() == null ? "" : s.status();
	}

	/** Status label with digits blanked so histograms group by behaviour rather than by numbers. */
	static String statusKey(String status) {
		var sb = new StringBuilder();
		boolean inNumber = false;
		for (int i = 0; i < status.length(); i++) {
			char c = status.charAt(i);
			if (Character.isDigit(c) || (inNumber && c == '.')) {
				if (!inNumber) {
					sb.append('#');
				}
				inNumber = true;
			} else {
				inNumber = false;
				sb.append(c);
			}
		}
		return sb.toString();
	}

	private static Vec3 bow(TorpedoSnapshot t) {
		var p = t.pose().position();
		double cp = Math.cos(t.pose().pitch()), sp = Math.sin(t.pose().pitch());
		double half = 2.5;
		return new Vec3(p.x() + Math.sin(t.pose().heading()) * cp * half,
				p.y() + Math.cos(t.pose().heading()) * cp * half, p.z() + sp * half);
	}

	private static double angle(double a) {
		return Math.atan2(Math.sin(a), Math.cos(a));
	}

	@Override
	public void onMatchEnd() {
	}
}
