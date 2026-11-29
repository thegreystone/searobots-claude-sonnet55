package se.hirt.searobots.sub.sonnet55.lab;

import se.hirt.searobots.api.ContactEstimate;
import se.hirt.searobots.api.FiringSolution;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.MatchResult;
import se.hirt.searobots.api.Purpose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.StrategicWaypoint;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoLaunchCommand;
import se.hirt.searobots.api.Waypoint;

import java.util.List;
import java.util.function.Consumer;

/**
 * Transparent wrapper around a controller that records what it hears and when it pings or shoots.
 * Behaviour is unchanged: every call is forwarded.
 */
final class Probe implements SubmarineController {

	private final SubmarineController delegate;
	private final Consumer<String> trace;
	private final long traceFrom;
	private final long traceTo;
	private final String tag;
	/** True only for this repo's own sub; see {@link Lab#isOwnSub}. */
	final boolean ownSub;

	long firstPassiveTick = -1;
	long firstClassifiedSubTick = -1;
	long firstTorpedoHeardTick = -1;
	long firstPingTick = -1;
	long firstLaunchTick = -1;
	int pings;
	long tick;
	long contactTicks;

	Probe(SubmarineController delegate, String tag, Consumer<String> trace, long traceFrom, long traceTo) {
		this.delegate = delegate;
		this.ownSub = Lab.isOwnSub(delegate);
		this.tag = tag;
		this.trace = trace;
		this.traceFrom = traceFrom;
		this.traceTo = traceTo;
	}

	@Override
	public String name() {
		return delegate.name();
	}

	@Override
	public String shortName() {
		return delegate.shortName();
	}

	@Override
	public void onMatchStart(MatchContext context) {
		delegate.onMatchStart(context);
	}

	@Override
	public void setObjectives(List<StrategicWaypoint> objectives) {
		delegate.setObjectives(objectives);
	}

	@Override
	public void onMatchEnd(MatchResult result) {
		delegate.onMatchEnd(result);
	}

	@Override
	public TorpedoController createTorpedoController() {
		return delegate.createTorpedoController();
	}

	@Override
	public void onTick(SubmarineInput input, SubmarineOutput output) {
		tick = input.tick();
		if (!input.sonarContacts().isEmpty()) {
			contactTicks++;
		}
		for (SonarContact c : input.sonarContacts()) {
			if (c.classification() == SonarContact.Classification.TORPEDO) {
				if (firstTorpedoHeardTick < 0) {
					firstTorpedoHeardTick = tick;
				}
			} else {
				if (firstPassiveTick < 0) {
					firstPassiveTick = tick;
				}
				if (c.classification() == SonarContact.Classification.SUBMARINE && firstClassifiedSubTick < 0) {
					firstClassifiedSubTick = tick;
				}
			}
		}
		delegate.onTick(input, new SubmarineOutput() {
			@Override
			public void setRudder(double value) {
				output.setRudder(value);
			}

			@Override
			public void setSternPlanes(double value) {
				output.setSternPlanes(value);
			}

			@Override
			public void setThrottle(double value) {
				output.setThrottle(value);
			}

			@Override
			public void setBallast(double value) {
				output.setBallast(value);
			}

			@Override
			public void setStatus(String status) {
				output.setStatus(status);
			}

			@Override
			public void activeSonarPing() {
				if (input.activeSonarCooldownTicks() <= 0) {
					pings++;
					if (firstPingTick < 0) {
						firstPingTick = tick;
					}
					if (trace != null && tick >= traceFrom && tick <= traceTo) {
						trace.accept(String.format("%7.1fs  PING by %s", tick / 50.0, tag));
					}
				}
				output.activeSonarPing();
			}

			@Override
			public void publishContactEstimate(ContactEstimate estimate) {
				output.publishContactEstimate(estimate);
			}

			@Override
			public void publishWaypoint(Waypoint waypoint) {
				output.publishWaypoint(waypoint);
			}

			@Override
			public void publishFiringSolution(FiringSolution solution) {
				output.publishFiringSolution(solution);
			}

			@Override
			public void launchTorpedo(TorpedoLaunchCommand command) {
				if (firstLaunchTick < 0) {
					firstLaunchTick = tick;
				}
				if (ownSub && trace != null && tick >= traceFrom && tick <= traceTo
						&& input.self().torpedoesRemaining() > 0) {
					String data = command.missionData() == null ? "" : command.missionData();
					trace.accept(String.format("%7.1fs  CMD %s mission=%s", tick / 50.0, tag, data));
				}
				output.launchTorpedo(command);
			}

			@Override
			public void setEngineClutch(boolean engaged) {
				output.setEngineClutch(engaged);
			}

			@Override
			public void publishStrategicWaypoint(Waypoint waypoint, Purpose purpose) {
				output.publishStrategicWaypoint(waypoint, purpose);
			}
		});
	}
}
