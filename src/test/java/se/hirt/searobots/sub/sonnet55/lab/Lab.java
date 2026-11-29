package se.hirt.searobots.sub.sonnet55.lab;

import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.VehicleConfig;
import se.hirt.searobots.engine.ControllerLoader;
import se.hirt.searobots.engine.ControllerLoader.ResolvedController;
import se.hirt.searobots.engine.SimulationListener;
import se.hirt.searobots.engine.SimulationListeners;
import se.hirt.searobots.engine.SimulationLoop;
import se.hirt.searobots.engine.SimulationLoop.ControllerLimits;
import se.hirt.searobots.engine.WorldGenerator;
import se.hirt.searobots.engine.replay.ReplayWriter;

import java.io.IOException;
import java.io.OutputStream;
import java.io.PrintStream;
import java.net.MalformedURLException;
import java.net.URL;
import java.net.URLClassLoader;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.SplittableRandom;
import java.util.TreeMap;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.function.Consumer;
import java.util.function.Supplier;
import java.util.stream.Collectors;

/**
 * Headless benchmark and debugging bench. Runs many league-rules matches in parallel and reports
 * ground-truth statistics that explain why games are won or lost.
 *
 * <pre>
 *   Lab [--sub SPEC] [--vs a,b,c] [--games N] [--seed HEX] [--threads N] [--minutes M] [-v]
 *   Lab --trace HEXSEED [--swap] --vs claude [--every SEC] [--from SEC] [--to SEC] [--status]
 * </pre>
 *
 * SPEC is a built-in alias, a class name, or {@code frozen:<classes-dir>} for an earlier build of
 * this sub (loaded in an isolated class loader) used as a self-play opponent.
 */
public final class Lab {

	static final String MY_CLASS = "se.hirt.searobots.sub.sonnet55.SonnetSubmarine";

	private static PrintStream out;

	record Result(int game, long seed, boolean swapped, int outcome, String reason, double seconds, int myHp, int oppHp,
			int myTorps, int oppTorps, long myCpuMs, long oppCpuMs, String myForfeit, String oppForfeit,
			GameRecorder rec, int mySlot, Probe me, Probe opp) {
	}

	private Lab() {
	}

	public static void main(String[] args) throws Exception {
		out = System.out;
		System.setOut(new PrintStream(OutputStream.nullOutputStream()));

		String sub = MY_CLASS;
		String vs = "default,gemini,claude,codex";
		int games = 24;
		long seed = 0x5055L;
		int threads = Math.max(1, Runtime.getRuntime().availableProcessors() - 4);
		int minutes = 120;
		boolean verbose = false;
		Long traceSeed = null;
		boolean swap = false;
		int every = 10;
		long from = 0;
		long to = Long.MAX_VALUE / 100;
		boolean statusChanges = false;
		boolean limits = true;
		String replay = null;
		String extraCp = null;

		for (int i = 0; i < args.length; i++) {
			switch (args[i]) {
			case "--sub" -> sub = args[++i];
			case "--vs" -> vs = args[++i];
			case "--games" -> games = Integer.parseInt(args[++i]);
			case "--seed" -> seed = Long.parseUnsignedLong(args[++i], 16);
			case "--threads" -> threads = Integer.parseInt(args[++i]);
			case "--minutes" -> minutes = Integer.parseInt(args[++i]);
			case "-v" -> verbose = true;
			case "--trace" -> traceSeed = Long.parseUnsignedLong(args[++i], 16);
			case "--swap" -> swap = true;
			case "--every" -> every = Integer.parseInt(args[++i]);
			case "--from" -> from = Long.parseLong(args[++i]);
			case "--to" -> to = Long.parseLong(args[++i]);
			case "--status" -> statusChanges = true;
			case "--no-limits" -> limits = false;
			case "--replay" -> replay = args[++i];
			case "--extra-cp" -> extraCp = args[++i];
			default -> throw new IllegalArgumentException("Unknown argument: " + args[i]);
			}
		}

		ClassLoader base = Lab.class.getClassLoader();
		ClassLoader loader = extraCp == null ? base : ControllerLoader.createClassLoader(extraCp, base);
		ResolvedController mine = resolve(sub, loader);

		if (traceSeed != null) {
			ResolvedController opponent = resolve(vs.split(",")[0], loader);
			Consumer<String> sink = out::println;
			Result r = play(1, traceSeed, swap, mine, opponent, minutes, limits, sink, every, from * 50, to * 50,
					statusChanges, replay == null ? null : Path.of(replay));
			out.println(describe(r, opponent));
			printTorpedoTable(r);
			return;
		}

		long[] seeds = deriveSeeds(seed, games);
		var summaries = new ArrayList<String>();
		int totalW = 0, totalL = 0, totalD = 0;
		long t0 = System.currentTimeMillis();
		try (ExecutorService pool = Executors.newFixedThreadPool(threads)) {
			var futures = new LinkedHashMap<ResolvedController, List<Future<Result>>>();
			for (String spec : vs.split(",")) {
				ResolvedController opponent = resolve(spec.trim(), loader);
				var list = new ArrayList<Future<Result>>();
				for (int g = 0; g < games; g++) {
					final int n = g + 1;
					final long s = seeds[g];
					final int m = minutes;
					final boolean lim = limits;
					list.add(pool.submit(() -> play(n, s, n % 2 == 0, mine, opponent, m, lim, null, 10, 0, 0, false,
							null)));
				}
				futures.put(opponent, list);
			}
			for (var entry : futures.entrySet()) {
				var results = new ArrayList<Result>();
				for (Future<Result> f : entry.getValue()) {
					try {
						results.add(f.get());
					} catch (ExecutionException e) {
						e.getCause().printStackTrace(System.err);
						throw e;
					}
				}
				if (verbose) {
					for (Result r : results) {
						out.println(describe(r, entry.getKey()));
					}
				}
				summaries.add(summarize(entry.getKey(), results));
				for (Result r : results) {
					if (r.outcome > 0) {
						totalW++;
					} else if (r.outcome < 0) {
						totalL++;
					} else {
						totalD++;
					}
				}
			}
		}
		summaries.forEach(out::println);
		int n = totalW + totalL + totalD;
		out.printf(Locale.ROOT, "TOTAL  W %d  L %d  D %d   win %.1f%%  loss %.1f%%   (%d games, %.0f s wall)%n", totalW,
				totalL, totalD, 100.0 * totalW / n, 100.0 * totalL / n, n, (System.currentTimeMillis() - t0) / 1000.0);
	}

	/**
	 * Clean-room guard. Mission data and torpedo guidance diagnostics are a controller's private
	 * workings, so the bench only shows them for this repo's own sub (including frozen builds of it).
	 * The decision depends on the class that is running, never on which side of the match it is on.
	 */
	static boolean isOwnSub(SubmarineController controller) {
		return controller.getClass().getName().equals(MY_CLASS);
	}

	static long[] deriveSeeds(long master, int count) {
		var rng = new SplittableRandom(master);
		long[] seeds = new long[count];
		for (int i = 0; i < count; i++) {
			seeds[i] = rng.nextLong();
		}
		return seeds;
	}

	private static ResolvedController resolve(String spec, ClassLoader loader) throws MalformedURLException {
		if (spec.startsWith("frozen:")) {
			String dir = spec.substring("frozen:".length());
			var frozen = new ChildFirstLoader(new URL[] {Path.of(dir).toUri().toURL()}, Lab.class.getClassLoader());
			Supplier<SubmarineController> factory = () -> {
				try {
					return (SubmarineController) frozen.loadClass(MY_CLASS).getConstructor().newInstance();
				} catch (ReflectiveOperationException e) {
					throw new IllegalStateException(e);
				}
			};
			String label = "frozen:" + Path.of(dir).getFileName();
			return new ResolvedController(label, "FZ", MY_CLASS, factory, VehicleConfig.submarine());
		}
		return ControllerLoader.resolve(spec, loader);
	}

	private static final class ChildFirstLoader extends URLClassLoader {
		ChildFirstLoader(URL[] urls, ClassLoader parent) {
			super(urls, parent);
		}

		@Override
		protected Class<?> loadClass(String name, boolean resolve) throws ClassNotFoundException {
			if (name.startsWith("se.hirt.searobots.sub.sonnet55.")) {
				synchronized (getClassLoadingLock(name)) {
					Class<?> c = findLoadedClass(name);
					if (c == null) {
						c = findClass(name);
					}
					if (resolve) {
						resolveClass(c);
					}
					return c;
				}
			}
			return super.loadClass(name, resolve);
		}
	}

	private static Result play(int game, long seed, boolean swapped, ResolvedController mine, ResolvedController opp,
			int minutes, boolean limits, Consumer<String> trace, int every, long from, long to, boolean statusChanges,
			Path replayPath) throws IOException {
		MatchConfig config = MatchConfig.withDefaults(seed).withMatchDurationTicks(minutes * 60 * 50);
		var world = new WorldGenerator().generate(config);
		var sim = new SimulationLoop();
		sim.setSpeedMultiplier(1e9);
		if (limits) {
			sim.setControllerLimits(ControllerLimits.leagueDefaults());
		}
		int mySlot = swapped ? 1 : 0;
		var me = new Probe(mine.factory().get(), "ME(S" + mySlot + ")", trace, from, to);
		var them = new Probe(opp.factory().get(), "OPP(S" + (1 - mySlot) + ")", trace, from, to);
		var controllers = new ArrayList<SubmarineController>();
		var vehicles = new ArrayList<VehicleConfig>();
		controllers.add(mySlot == 0 ? me : them);
		controllers.add(mySlot == 0 ? them : me);
		vehicles.add(mySlot == 0 ? mine.vehicleConfig() : opp.vehicleConfig());
		vehicles.add(mySlot == 0 ? opp.vehicleConfig() : mine.vehicleConfig());
		boolean[] ownBySlot = {(mySlot == 0 ? me : them).ownSub, (mySlot == 0 ? them : me).ownSub};
		var rec = new GameRecorder(ownBySlot, trace, every, from, to, statusChanges);
		if (trace != null) {
			trace.accept(String.format("seed=%016x swap=%s me=S%d spawns=%s", seed, swapped, mySlot,
					world.spawnPoints().stream()
							.map(p -> String.format("(%.0f,%.0f,%.0f)", p.x(), p.y(), p.z()))
							.collect(Collectors.joining(" "))));
			trace.accept("thermals=" + world.thermalLayers());
		}
		if (replayPath != null) {
			sim.setTicksAfterDecision(25 * 50);
			try (var writer = new ReplayWriter(config, world.spawnPoints(), replayPath, 256L * 1024 * 1024)) {
				sim.run(world, controllers, vehicles, SimulationListeners.composite(rec, writer));
			}
		} else {
			sim.run(world, controllers, vehicles, (SimulationListener) rec);
		}
		var outcome = sim.matchOutcome();
		var c0 = outcome.controllers().get(mySlot);
		var c1 = outcome.controllers().get(1 - mySlot);
		boolean meAlive = c0.hp() > 0 && !c0.forfeited();
		boolean oppAlive = c1.hp() > 0 && !c1.forfeited();
		int result = meAlive && !oppAlive ? 1 : (!meAlive && oppAlive ? -1 : 0);
		String reason;
		if (meAlive && oppAlive) {
			reason = "TIMEOUT";
		} else if (!meAlive && !oppAlive) {
			reason = "MUTUAL(" + rec.deathCause[mySlot] + "/" + rec.deathCause[1 - mySlot] + ")";
		} else {
			reason = meAlive ? rec.deathCause[1 - mySlot] : rec.deathCause[mySlot];
		}
		return new Result(game, seed, swapped, result, reason, outcome.tick() / 50.0, c0.hp(), c1.hp(),
				c0.torpedoesFired(), c1.torpedoesFired(), c0.cpuNanos() / 1_000_000, c1.cpuNanos() / 1_000_000,
				c0.forfeitReason(), c1.forfeitReason(), rec, mySlot, me, them);
	}

	private static String describe(Result r, ResolvedController opp) {
		String o = r.outcome > 0 ? "WIN " : r.outcome < 0 ? "LOSS" : "DRAW";
		return String.format(Locale.ROOT,
				"%2d %016x %s %s vs %-8s %-28s %6.0fs hp=%4d/%4d torps=%d/%d first heard me/opp=%4.0f/%4.0f ping=%d/%d launch=%4.0f/%4.0f cpu=%d%s",
				r.game, r.seed, r.swapped ? "S1" : "S0", o, opp.displayName(), r.reason, r.seconds, r.myHp, r.oppHp,
				r.myTorps, r.oppTorps, secs(r.me.firstPassiveTick), secs(r.opp.firstPassiveTick), r.me.pings, r.opp.pings,
				secs(r.me.firstLaunchTick), secs(r.opp.firstLaunchTick), r.myCpuMs,
				(r.myForfeit.isEmpty() ? "" : " MYFORFEIT:" + r.myForfeit)
						+ (r.oppForfeit.isEmpty() ? "" : " OPPFORFEIT:" + r.oppForfeit));
	}

	private static double secs(long tick) {
		return tick < 0 ? -1 : tick / 50.0;
	}

	private static void printTorpedoTable(Result r) {
		out.println("torp owner  launchT  launchR  minEnemy  detEnemy  detOwn  dmgE dmgO fuel speed  phases");
		for (var l : r.rec.torpedoes.values()) {
			out.printf(Locale.ROOT, "%4d  %s  %7.1f  %7.0f  %8.1f  %8.1f  %6.1f  %4d %4d %4.0f %5.1f  %s%n", l.id,
					l.owner == r.mySlot ? "ME " : "OPP", l.firstTick / 50.0, l.rangeAtLaunch, l.minEnemyDist,
					l.detonationEnemyDist, l.detonationOwnDist, l.damageToEnemy, l.damageToOwner, l.fuelAtEnd,
					l.speedAtEnd, l.phases);
		}
		out.println("damage events:");
		for (var d : r.rec.damage) {
			out.printf(Locale.ROOT, "  %7.1fs  S%d(%s) -%d %s%n", d.tick / 50.0, d.victim,
					d.victim == r.mySlot ? "ME" : "OPP", d.amount, d.cause);
		}
	}

	private static String summarize(ResolvedController opp, List<Result> results) {
		int w = 0, l = 0, d = 0;
		var myDeaths = new TreeMap<String, Integer>();
		var oppDeaths = new TreeMap<String, Integer>();
		var drawReasons = new TreeMap<String, Integer>();
		var winTimes = new ArrayList<Double>();
		var lossTimes = new ArrayList<Double>();
		int myFired = 0, myDamaging = 0, myNear = 0, mySelfHit = 0, oppFired = 0, oppDamaging = 0;
		var myMin = new ArrayList<Double>();
		var myRange = new ArrayList<Double>();
		var myHitRange = new ArrayList<Double>();
		var oppRange = new ArrayList<Double>();
		long maxCpu = 0;
		double sumCpu = 0;
		int heardFirst = 0, heardBoth = 0;
		for (Result r : results) {
			if (r.outcome > 0) {
				w++;
				winTimes.add(r.seconds);
				oppDeaths.merge(r.reason, 1, Integer::sum);
			} else if (r.outcome < 0) {
				l++;
				lossTimes.add(r.seconds);
				myDeaths.merge(r.reason, 1, Integer::sum);
			} else {
				d++;
				drawReasons.merge(r.reason, 1, Integer::sum);
			}
			for (var t : r.rec.torpedoes.values()) {
				if (t.owner == r.mySlot) {
					myFired++;
					myRange.add(t.rangeAtLaunch);
					myMin.add(Math.min(t.minEnemyDist, 99999));
					if (t.damageToEnemy > 0) {
						myDamaging++;
						myHitRange.add(t.rangeAtLaunch);
					}
					if (t.minEnemyDist < 60) {
						myNear++;
					}
					if (t.damageToOwner > 0) {
						mySelfHit++;
					}
				} else {
					oppFired++;
					oppRange.add(t.rangeAtLaunch);
					if (t.damageToEnemy > 0) {
						oppDamaging++;
					}
				}
			}
			maxCpu = Math.max(maxCpu, r.myCpuMs);
			sumCpu += r.myCpuMs;
			if (r.me.firstPassiveTick >= 0 && r.opp.firstPassiveTick >= 0) {
				heardBoth++;
				if (r.me.firstPassiveTick <= r.opp.firstPassiveTick) {
					heardFirst++;
				}
			}
		}
		var sb = new StringBuilder();
		sb.append(String.format(Locale.ROOT, "vs %-10s W %2d  L %2d  D %2d  (%.0f%% win, %.0f%% loss)%n",
				opp.displayName(), w, l, d, 100.0 * w / results.size(), 100.0 * l / results.size()));
		sb.append(String.format(Locale.ROOT, "   wins by %s (median %.0fs) | losses by %s (median %.0fs) | draws %s%n",
				oppDeaths, median(winTimes), myDeaths, median(lossTimes), drawReasons));
		sb.append(String.format(Locale.ROOT,
				"   my torps %d: damaging %d (%.0f%%), within60m %d, selfHit %d; med launchR %.0f, hit launchR %.0f, med minDist %.0f%n",
				myFired, myDamaging, myFired == 0 ? 0 : 100.0 * myDamaging / myFired, myNear, mySelfHit,
				median(myRange), median(myHitRange), median(myMin)));
		sb.append(String.format(Locale.ROOT,
				"   opp torps %d: damaging %d (%.0f%%), med launchR %.0f | I heard first %d/%d | my CPU avg %.0f max %d ms",
				oppFired, oppDamaging, oppFired == 0 ? 0 : 100.0 * oppDamaging / oppFired, median(oppRange),
				heardFirst, heardBoth, sumCpu / results.size(), maxCpu));
		return sb.toString();
	}

	private static double median(List<Double> values) {
		if (values.isEmpty()) {
			return Double.NaN;
		}
		var copy = new ArrayList<>(values);
		Collections.sort(copy);
		return copy.get(copy.size() / 2);
	}
}
