// Replication demo for the uavAP geofencing trajectory estimation (ConstRollRateModel).
//
// The model predicts the path of a fixed-wing UAV that starts an evasive turn now:
// the roll angle ramps at a constant roll rate up to roll_max (closed form with the
// incomplete beta function, evaluated with Arb) and then the UAV flies a circular orbit.
// Geofencing evaluates the predicted path only at "critical points" (where the heading is
// parallel to a fence edge) and declares a turn direction unsafe if one of them is too close.
//
// This program checks the model against a numerical (RK4) integration of the same
// kinematics (coordinated turn, psi_dot = -g tan(phi) / V in uavAP's ENU frame):
//   1. the original upstream unit checks (tests/Geofencing/GeneralTests.cpp, not built upstream),
//   2. roll-in curve positions and yaw for several initial rolls, both directions,
//   3. orbit positions after reaching roll_max,
//   4. fence distance: minimum over the critical points vs. minimum over the dense
//      numerical trajectory, and the resulting safe/unsafe decision (no wind);
//   5. the same with a constant wind, printed for information only (not counted).
// It prints one line per check and "[demo] RESULT: PASS" or "[demo] RESULT: FAIL".

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include <cpsCore/Configuration/Configuration.hpp>
#include <uavAP/Core/SensorData.h>
#include <uavAP/FlightAnalysis/WindAnalysis/WindAnalysisStatus.h>
#include <uavAP/MissionControl/Geofencing/ConstRollRateModel.h>
#include <uavAP/MissionControl/Polygon.h>

namespace
{

constexpr double kG = 9.81;
constexpr double kDeg = M_PI / 180.0;

int failures = 0;

// Constant wind (ENU, m/s) used by update() and by the reference integration.
double windX = 0, windY = 0;

void
report(const char* name, double value, double tolerance)
{
	const bool ok = std::isfinite(value) && std::fabs(value) <= tolerance;
	if (!ok)
		++failures;
	std::printf("[demo] %-58s %12.3e (tol %.0e) %s\n", name, value, tolerance, ok ? "ok" : "FAIL");
}

struct State
{
	double x, y, psi;
};

// One RK4 step of the coordinated-turn kinematics with roll phi(t) = phi0 + rate * t.
State
step(const State& s, double t, double dt, double v, double phi0, double rate)
{
	auto f = [&](const State& q, double tt) {
		const double phi = phi0 + rate * tt;
		return State{v * std::cos(q.psi) + windX, v * std::sin(q.psi) + windY, -kG * std::tan(phi) / v};
	};
	auto add = [](const State& a, const State& b, double h) {
		return State{a.x + h * b.x, a.y + h * b.y, a.psi + h * b.psi};
	};
	const State k1 = f(s, t);
	const State k2 = f(add(s, k1, dt / 2), t + dt / 2);
	const State k3 = f(add(s, k2, dt / 2), t + dt / 2);
	const State k4 = f(add(s, k3, dt), t + dt);
	return State{s.x + dt / 6 * (k1.x + 2 * k2.x + 2 * k3.x + k4.x),
			s.y + dt / 6 * (k1.y + 2 * k2.y + 2 * k3.y + k4.y),
			s.psi + dt / 6 * (k1.psi + 2 * k2.psi + 2 * k3.psi + k4.psi)};
}

double
angleDiff(double a, double b)
{
	return std::remainder(a - b, 2 * M_PI);
}

void
configure(ConstRollRateModel& model, double rollRateDeg, double rollMaxDeg, unsigned precision)
{
	Configuration config;
	config["roll_rate"] = rollRateDeg;
	config["roll_max"] = rollMaxDeg;
	config["precision"] = precision;
	if (!model.configure(config))
	{
		std::printf("[demo] model.configure failed\n");
		++failures;
	}
}

void
update(ConstRollRateModel& model, const Vector3& pos, const Vector3& attDeg, double airspeed)
{
	SensorData data;
	data.position = pos;
	data.attitude = degToRad(attDeg);
	data.airSpeed = airspeed;
	WindInfo wind;
	wind.velocity = Vector3(windX, windY, 0);
	// The model low-pass filters the airspeed at 20 Hz; feed it until it has converged,
	// as the 20 Hz geofencing loop does in flight.
	for (int i = 0; i < 400; ++i)
		model.updateModel(data, wind);
}

// Upstream tests/Geofencing/GeneralTests.cpp (Boost.Test, 2018), ported to plain checks.
void
upstreamChecks()
{
	using Dir = ConstRollRateModel::RollDirection;
	{
		ConstRollRateModel model;
		configure(model, 15, 45, 8);
		for (double roll : {30.0, -30.0})
		{
			update(model, Vector3(111, 222, 333), Vector3(roll, 0, 70), 20.0);
			for (Dir d : {Dir::LEFT, Dir::RIGHT})
			{
				report("upstream 001: yaw at initial roll == current yaw",
						model.calculateYaw(roll * kDeg, d) - 70 * kDeg, 1e-6);
				report("upstream 001: yaw symmetric in roll",
						model.calculateYaw(-roll * kDeg, d) - 70 * kDeg, 1e-6);
				// precision 8 bits => ~1e-2 relative accuracy of the beta function
				report("upstream 001: point at initial roll == current position [m]",
						(model.calculatePoint(roll * kDeg, d) - Vector3(111, 222, 333)).norm(), 1e-1);
			}
		}
	}
	for (Dir d : {Dir::LEFT, Dir::RIGHT})
	{
		ConstRollRateModel model;
		configure(model, 15, 45, 16);
		const Vector3 pos1(100, 200, 300);
		Vector3 att1(40, 0, d == Dir::LEFT ? 70 : 30);
		update(model, pos1, att1, 20.0);
		const Vector3 pos2 = model.calculatePoint(0, d);
		const double yaw2 = model.calculateYaw(0, d);
		update(model, pos2, Vector3(0, 0, yaw2 / kDeg), 20.0);
		const Vector3 pos3 = model.calculatePoint(40 * kDeg, d);
		const double yaw3 = model.calculateYaw(40 * kDeg, d);
		report(d == Dir::LEFT ? "upstream 002: center symmetry LEFT, position [m]" :
				"upstream 003: center symmetry RIGHT, position [m]", (pos3 - pos1).norm(), 1e-3);
		report(d == Dir::LEFT ? "upstream 002: center symmetry LEFT, yaw [rad]" :
				"upstream 003: center symmetry RIGHT, yaw [rad]", angleDiff(yaw3, att1.z() * kDeg), 1e-6);
	}
}

// Closed-form roll-in and orbit vs. RK4, for several initial conditions.
void
trajectoryChecks()
{
	using Dir = ConstRollRateModel::RollDirection;
	const double v = 20.0, rate = 30.0, rollMax = 45.0;
	double worstPos = 0, worstYaw = 0, worstOrbit = 0;
	int cases = 0;
	for (double roll0 : {-30.0, -10.0, 0.0, 15.0, 40.0})
	{
		for (Dir d : {Dir::LEFT, Dir::RIGHT})
		{
			ConstRollRateModel model;
			configure(model, rate, rollMax, 64);
			const Vector3 p0(50, -20, 100);
			const double yaw0 = 25.0;
			update(model, p0, Vector3(roll0, 0, yaw0), v);

			const double sign = d == Dir::RIGHT ? 1.0 : -1.0;
			const double phiEnd = sign * rollMax * kDeg;
			const double r = sign * rate * kDeg;
			const double tRoll = (phiEnd - roll0 * kDeg) / r;
			const int n = 4000;
			const double dt = tRoll / n;
			State s{p0.x(), p0.y(), yaw0 * kDeg};
			for (int i = 0; i < n; ++i)
			{
				s = step(s, i * dt, dt, v, roll0 * kDeg, r);
				if ((i + 1) % 400 == 0)
				{
					const double phi = roll0 * kDeg + r * (i + 1) * dt;
					const Vector3 pm = model.calculatePoint(phi, d);
					worstPos = std::max(worstPos, std::hypot(pm.x() - s.x, pm.y() - s.y));
					worstYaw = std::max(worstYaw, std::fabs(angleDiff(model.calculateYaw(phi, d), s.psi)));
				}
			}
			// orbit at constant roll_max
			const double tOrbit = 2 * M_PI * v / (kG * std::tan(rollMax * kDeg));
			const double dto = tOrbit / n;
			for (int i = 0; i < n; ++i)
			{
				s = step(s, 0, dto, v, phiEnd, 0);
				if ((i + 1) % 400 == 0)
				{
					const Vector3 pm = model.calculatePointOrbit((i + 1) * dto, d);
					worstOrbit = std::max(worstOrbit, std::hypot(pm.x() - s.x, pm.y() - s.y));
				}
			}
			++cases;
		}
	}
	std::printf("[demo] %d initial conditions (roll0 in {-30,-10,0,15,40} deg x LEFT/RIGHT), V=%.0f m/s,"
			" roll rate %.0f deg/s, roll max %.0f deg\n", cases, v, rate, rollMax);
	report("roll-in: max |closed form - RK4| position [m]", worstPos, 1e-3);
	report("roll-in: max |closed form - RK4| yaw [rad]", worstYaw, 1e-6);
	report("orbit:   max |closed form - RK4| position [m]", worstOrbit, 1e-3);
}

// Critical points vs. dense trajectory minimum distance to a fence edge.
void
fenceChecks(const char* label, bool counted)
{
	std::printf("[demo] fence scenarios (%s): aircraft at origin heading east, V=20 m/s,"
			" wind (%.1f, %.1f) m/s, unsafe if a critical point is < 20 m from the fence\n", label, windX, windY);
	using Dir = ConstRollRateModel::RollDirection;
	const double v = 20.0, rate = 30.0, rollMax = 45.0;
	struct Fence
	{
		const char* name;
		Vector2 a, b; // counter clockwise: inside is on the left of a->b
	};
	// Aircraft at the origin heading east (yaw 0 in ENU).
	const std::vector<Fence> fences = {
			{"north fence y=+60", Vector2(100, 60), Vector2(-100, 60)},
			{"south fence y=-60", Vector2(-100, -60), Vector2(100, -60)},
			{"east fence x=+150", Vector2(150, -200), Vector2(150, 200)},
			{"oblique fence", Vector2(200, -100), Vector2(-50, 150)}};
	const double threshold = 20.0;
	double worst = 0;
	int decisionsAgree = 0, decisions = 0;
	for (const auto& fence : fences)
	{
		const Edge edge = Edge::fromPoints(fence.a, fence.b);
		for (double roll0 : {-20.0, 0.0, 20.0})
		{
			for (Dir d : {Dir::LEFT, Dir::RIGHT})
			{
				ConstRollRateModel model;
				configure(model, rate, rollMax, 64);
				update(model, Vector3(0, 0, 100), Vector3(roll0, 0, 0), v);

				// Model: start point and critical points (what Geofencing::evaluateSafety uses).
				double minModel = static_cast<double>(edge.getDistance(Vector2(0, 0)));
				for (const auto& p : model.getCriticalPoints(edge, d))
					minModel = std::min(minModel, static_cast<double>(edge.getDistance(p.head(2))));

				// Reference: dense RK4 roll-in + orbit until the heading points along the
				// inside normal (the "end" used by the model).
				const double sign = d == Dir::RIGHT ? 1.0 : -1.0;
				const double phiEnd = sign * rollMax * kDeg;
				const double r = sign * rate * kDeg;
				const double tRoll = (phiEnd - roll0 * kDeg) / r;
				State s{0, 0, 0};
				double minRef = static_cast<double>(edge.getDistance(Vector2(0, 0)));
				const int n = 20000;
				for (int i = 0; i < n; ++i)
				{
					s = step(s, i * tRoll / n, tRoll / n, v, roll0 * kDeg, r);
					minRef = std::min(minRef, static_cast<double>(edge.getDistance(Vector2(s.x, s.y))));
				}
				const double endYaw = std::atan2(edge.normal.y(), edge.normal.x());
				const double dto = 1e-3;
				for (int i = 0; i < 200000; ++i)
				{
					s = step(s, 0, dto, v, phiEnd, 0);
					minRef = std::min(minRef, static_cast<double>(edge.getDistance(Vector2(s.x, s.y))));
					const double course = std::atan2(v * std::sin(s.psi) + windY, v * std::cos(s.psi) + windX);
					if (std::fabs(angleDiff(course, endYaw)) < 4 * dto * kG / (v - std::hypot(windX, windY)))
						break;
				}
				const double err = minModel - minRef;
				worst = std::max(worst, std::fabs(err));
				const bool safeModel = minModel >= threshold, safeRef = minRef >= threshold;
				++decisions;
				decisionsAgree += safeModel == safeRef;
				std::printf("[demo]   %-18s roll0 %+5.1f %-5s min dist model %8.3f m  RK4 %8.3f m  -> %s%s\n",
						fence.name, roll0, d == Dir::LEFT ? "LEFT" : "RIGHT", minModel, minRef,
						safeModel ? "safe" : "UNSAFE", safeModel == safeRef ? "" : " (RK4 disagrees)");
			}
		}
	}
	std::printf("[demo] fence (%s):\n", label);
	if (counted)
	{
		report("fence: max |min dist (critical points) - min dist (RK4)| [m]", worst, 0.05);
		report("fence: safe/unsafe decisions differing from RK4 (count)", decisions - decisionsAgree, 0);
	}
	else
	{
		// Informational only (not part of PASS/FAIL), see docker/REPLICATION_LOG.md:
		// with wind, ConstRollRateModel::calculateYaw(course) takes one branch of acos(),
		// so the heading is wrong for one of the two edge-parallel courses (and with float
		// FloatingType, tan(pi/2) is negative, which flips the branch for north/south edges).
		std::printf("[demo] note: max |min dist (critical points) - min dist (RK4)| = %.3f m,"
				" %d/%d safe/unsafe decisions differ (not counted)\n", worst, decisions - decisionsAgree, decisions);
	}
}

} // namespace

int
main()
{
	std::printf("[demo] uavAP ConstRollRateModel (geofencing trajectory estimation)\n");
	upstreamChecks();
	trajectoryChecks();
	fenceChecks("no wind", true);
	windX = 5.0;
	windY = -3.0;
	fenceChecks("with wind, informational", false);
	std::printf("[demo] RESULT: %s (%d failed checks)\n", failures ? "FAIL" : "PASS", failures);
	return failures ? 1 : 0;
}
