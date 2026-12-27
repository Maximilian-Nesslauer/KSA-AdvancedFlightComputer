//! The engine in systems other than the built-in one, and the built-in one against the results it
//! gave before it could do any other.

use std::sync::Arc;

use engine::bodies::{elements_from_state, planets, OrbitElements, Physical, Planet};
use engine::kepler::propagate;
use engine::lambert::V3;
use engine::mga::{search, search_in, search_sequence, Leg, Monitor, Problem, Progress, Route, Stopped};
use engine::mga1dsm::Refiner;
use engine::system::{Arrival, Orbit, Periapsis, System};
use engine::{DAY_S, MU_SUN_KM};

struct Quiet;
impl Monitor for Quiet {
    fn branch(&mut self, _: &Progress) {}
}

fn dist(a: V3, b: V3) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}

#[allow(clippy::too_many_arguments)]
fn problem(from: usize, to: usize, start: f64, end: f64, max_flybys: usize, capture: bool, max_tof: f64, step: f64, margin: f64) -> Problem {
    Problem { from, to, launch_start: start, launch_end: end, max_flybys, capture, time_cost: 0.0, max_tof, step, margin }
}

#[test]
fn solar_system_gives_the_original_results() {
    let data: serde_json::Value = serde_json::from_str(include_str!("data/original_results.json")).unwrap();
    let cassini = problem(2, 5, -1095.5, -548.5, 4, true, 3650.0, 5.0, 0.0);
    let cases: [(&str, Vec<Route>); 5] = [
        ("ej", search(&problem(2, 4, 10957.5, 11687.5, 2, true, 2500.0, 10.0, 0.15), &mut |_| {})),
        ("eme", search(&problem(2, 0, 9600.0, 10300.0, 2, true, 900.0, 6.0, 0.3), &mut |_| {})),
        ("mev", search(&problem(0, 1, 9600.0, 9900.0, 2, true, 500.0, 4.0, 0.3), &mut |_| {})),
        ("un", search(&problem(2, 7, 9800.0, 10900.0, 2, false, 9000.0, 30.0, 0.2), &mut |_| {})),
        ("cass", search_sequence(&cassini, &[1, 1, 2, 4, 5])),
    ];
    for (name, routes) in &cases {
        let want: Vec<_> = data["routes"].as_array().unwrap().iter().filter(|r| r["case"] == *name).collect();
        assert_eq!(routes.len(), want.len(), "{name}");
        for (r, w) in routes.iter().zip(want) {
            assert_eq!(serde_json::json!(r.bodies), w["bodies"], "{name}");
            for (d, dw) in r.dates.iter().zip(w["dates"].as_array().unwrap()) {
                assert!((d - dw.as_f64().unwrap()).abs() < 1e-9, "{name}");
            }
            assert!((r.cost.score() - w["score"].as_f64().unwrap()).abs() < 1e-9, "{name}");
        }
    }
    let mut refiner = Refiner::new(vec![2, 1, 1, 2, 4, 5], cases[4].1[0].dates.clone(), -1095.5, -548.5, true, 0.0, 3650.0, 5.0, 1);
    refiner.evolve(400);
    // A whole run's rounding differs between maths libraries, so only its result is compared.
    let want = data["refiner"][0]["best_score"].as_f64().unwrap();
    assert!((refiner.best_score() / want - 1.0).abs() < 0.02, "{} vs {want}", refiner.best_score());
}

/// The planets as bodies in orbit around any Sun, from their states on `day`, which becomes day 0.
/// Lengths are multiplied by `k` and times by `t`: the same orbits seen at another scale.
fn scaled_sun(day: f64, k: f64, t: f64) -> System {
    let mu = MU_SUN_KM * k.powi(3) / (t * t);
    let bodies = planets()
        .iter()
        .map(|p| {
            let (r, v) = p.state_at(day);
            let el = elements_from_state(r.map(|c| c * k), v.map(|c| c * k / t), mu).unwrap();
            let radius_km = p.radius_km * k;
            Planet::orbiting(&p.name, mu, el, Physical { mu: p.mu * k.powi(3) / (t * t), radius_km, safe_radius_km: p.safe_radius * radius_km, soi_km: None })
        })
        .collect();
    let mut sys = System::new(mu, bodies);
    sys.capture = Orbit { periapsis: Periapsis::Lowest, e: 0.9 };
    sys
}

#[test]
fn callers_bodies_reproduce_the_solar_system() {
    // The planets handed over as state vectors, with the solar assumptions, give the built-in routes.
    let day = 10957.5;
    let mut sys = scaled_sun(day, 1.0, 1.0);
    sys.parking = System::solar().parking;
    sys.tuning = System::solar().tuning;
    let prob = problem(2, 4, day, day + 730.0, 2, true, 2500.0, 10.0, 0.15);
    let shifted = Problem { launch_start: 0.0, launch_end: 730.0, ..prob.clone() };
    let want = search(&prob, &mut |_| {});
    let got = search_in(&sys, &shifted, None, usize::MAX, &mut Quiet).unwrap();
    assert_eq!(got.len(), want.len());
    for (g, w) in got.iter().zip(&want) {
        assert_eq!(g.bodies, w.bodies);
        // The built-in elements drift with time and these don't: a few metres per second in 9 years.
        assert!((g.cost.dv() - w.cost.dv()).abs() < 0.03, "{} vs {}", g.cost.dv(), w.cost.dv());
        for (a, b) in g.dates.iter().zip(&w.dates) {
            assert!((a + day - b).abs() <= prob.step + 1e-9, "{a} vs {}", b - day);
        }
    }
}

#[test]
fn a_miniature_system_behaves_like_the_full_one() {
    // The same system 1/1000 the size, running 200 times faster. Every heuristic has to scale for
    // the search to visit the same branches and give the same dates and speeds, scaled.
    let (k, t) = (1e-3, 5e-3);
    let prob = problem(2, 4, 0.0, 730.0, 2, true, 2500.0, 10.0, 0.15);
    let small = Problem { launch_end: 730.0 * t, max_tof: 2500.0 * t, step: 10.0 * t, ..prob.clone() };
    let (big_sys, small_sys) = (scaled_sun(10957.5, 1.0, 1.0), scaled_sun(10957.5, k, t));
    let big = search_in(&big_sys, &prob, None, usize::MAX, &mut Quiet).unwrap();
    let mini = search_in(&small_sys, &small, None, usize::MAX, &mut Quiet).unwrap();
    assert!(!big.is_empty());
    assert_eq!(big.len(), mini.len());
    for (a, b) in big.iter().zip(&mini) {
        assert_eq!(a.bodies, b.bodies);
        assert!((b.cost.dv() / (a.cost.dv() * k / t) - 1.0).abs() < 1e-6);
        for (x, y) in a.dates.iter().zip(&b.dates) {
            assert!((x * t - y).abs() < 1e-9);
        }
    }
    // Refinement too, from the same random stream.
    let refine = |sys: &System, prob: &Problem, r: &Route| {
        let mut f = Refiner::new_in(sys, prob, &r.bodies, &r.dates, 3);
        f.evolve(300);
        f.best_score() / (r.cost.score() * 1000.0)
    };
    let (a, b) = (refine(&big_sys, &prob, &big[0]), refine(&small_sys, &small, &mini[0]));
    assert!(a < 1.0 && b < 1.0 && (a - b).abs() < 0.03, "refined to {a} and {b} of the grid route");
}

/// Jupiter's large moons (mean orbits, tilted a little so that nothing is exactly flat).
fn galilean() -> System {
    const MU_JUPITER: f64 = 126_686_534.0;
    let moon = |name: &str, a_km: f64, e: f64, i_deg: f64, m: f64, mu: f64, radius_km: f64| {
        let el = OrbitElements {
            a_km,
            e,
            i_deg,
            raan_deg: 3.0 * m,
            argp_deg: 40.0,
            mean_anomaly_deg: m,
            mean_motion_deg_day: None,
            raan_rate_deg_day: 0.0,
            argp_rate_deg_day: 0.0,
        };
        Planet::orbiting(name, MU_JUPITER, el, Physical { mu, radius_km, safe_radius_km: radius_km + 50.0, soi_km: None })
    };
    System::new(
        MU_JUPITER,
        vec![
            moon("Io", 421_700.0, 0.0041, 0.05, 20.0, 5_959.9, 1_821.6),
            moon("Europa", 671_034.0, 0.0094, 0.47, 100.0, 3_202.7, 1_560.8),
            moon("Ganymede", 1_070_412.0, 0.0013, 0.20, 190.0, 9_887.8, 2_634.1),
            moon("Callisto", 1_882_709.0, 0.0074, 0.19, 300.0, 7_179.3, 2_410.3),
            // A craft in orbit between Europa and Ganymede: no gravity, no size.
            Planet::orbiting(
                "Station",
                MU_JUPITER,
                OrbitElements {
                    a_km: 850_000.0, e: 0.01, i_deg: 0.3, raan_deg: 0.0, argp_deg: 0.0, mean_anomaly_deg: 10.0,
                    mean_motion_deg_day: None, raan_rate_deg_day: 0.0, argp_rate_deg_day: 0.0,
                },
                Physical { mu: 0.0, radius_km: 0.0, safe_radius_km: 0.0, soi_km: None },
            ),
        ],
    )
}

/// Flies each leg with the independent propagator and checks that it meets the next body.
fn check_legs(sys: &System, bodies: &[usize], legs: &[Leg]) {
    for (k, l) in legs.iter().enumerate() {
        let (r, v) = propagate(l.r1, l.v1, (l.burn - l.depart) * DAY_S, sys.mu);
        assert!(dist(r, l.r_burn) < 1e-2 && dist(v, l.v_before) < 1e-6);
        let (r, v) = propagate(l.r_burn, l.v_after, (l.arrive - l.burn) * DAY_S, sys.mu);
        let (want, _) = sys.bodies[bodies[k + 1]].state_at(l.arrive);
        assert!(dist(r, want) < 1e-6 * dist(want, [0.0; 3]) && dist(v, l.v2) < 1e-6, "leg {k} misses by {} km", dist(r, want));
    }
}

#[test]
fn moons_of_a_planet() {
    let sys = galilean();
    assert!((sys.bodies[0].period_days() - 1.769).abs() < 0.002, "Io's period {}", sys.bodies[0].period_days());
    let prob = problem(3, 1, 0.0, 14.0, 2, true, 30.0, 0.15, 0.3);
    prob.check(&sys, None).unwrap();
    let routes = search_in(&sys, &prob, None, usize::MAX, &mut Quiet).unwrap();
    assert!(!routes.is_empty());
    // Flying past Ganymede on the way in is the point of a moon tour.
    assert!(routes[0].bodies.len() > 2, "{:?}", routes[0].bodies);
    let direct = &search_in(&sys, &prob, Some(&[1]), usize::MAX, &mut Quiet).unwrap()[0];
    assert!(routes[0].cost.dv() < direct.cost.dv());
    for r in &routes {
        let (cost, legs) = prob.route(&sys, &r.bodies, &r.dates).unwrap();
        assert!((cost.score() - r.grid_score).abs() < 1e-3);
        check_legs(&sys, &r.bodies, &legs);
    }
    let mut refiner = Refiner::new_in(&sys, &prob, &routes[0].bodies, &routes[0].dates, 5);
    refiner.evolve(500);
    let (b, legs) = refiner.legs(&refiner.best()).unwrap();
    assert!(b.score() < routes[0].cost.score() * 1.05, "{} vs {}", b.score(), routes[0].cost.score());
    check_legs(&sys, &routes[0].bodies, &legs);
    for l in &legs[1..] {
        let f = l.flyby.unwrap();
        let p = &sys.bodies[routes[0].bodies[1]];
        assert!(f.periapsis_km >= p.safe_radius * p.radius_km - 1e-6);
    }
}

#[test]
fn a_station_is_a_target_and_a_departure() {
    let sys = galilean();
    let prob = problem(3, 4, 0.0, 10.0, 1, true, 20.0, 0.15, 0.2);
    let there = &search_in(&sys, &prob, None, usize::MAX, &mut Quiet).unwrap()[0];
    // Matching speed with something that has no gravity costs the whole relative speed.
    assert!((there.cost.arrival - there.cost.vinf_arrive).abs() < 1e-12);
    let back = Problem { from: 4, to: 3, ..prob.clone() };
    let back = &search_in(&sys, &back, None, usize::MAX, &mut Quiet).unwrap()[0];
    assert!((back.cost.departure - back.cost.vinf_launch).abs() < 1e-12);
    assert!(prob.check(&sys, Some(&[4, 3])).is_err());
    assert!(Problem { to: 3, ..prob }.check(&sys, Some(&[4, 3])).unwrap_err().contains("Station"));
}

#[test]
fn a_fixed_sequence_may_pass_its_target() {
    let sys = galilean();
    let prob = problem(3, 1, 0.0, 10.0, 0, true, 30.0, 0.15, 0.2);
    let routes = search_in(&sys, &prob, Some(&[1, 2, 1]), usize::MAX, &mut Quiet).unwrap();
    assert!(routes.iter().all(|r| r.bodies == [3, 1, 2, 1]) && !routes.is_empty());
}

#[test]
fn retrograde_systems_are_searched_about_their_own_pole() {
    // The moons with every orbit turned over: the pole follows, and the costs stay the same.
    let sys = galilean();
    let prob = problem(3, 1, 0.0, 14.0, 1, true, 30.0, 0.15, 0.3);
    let flip = |c: V3| [c[0], -c[1], -c[2]];
    let bodies = sys.bodies[..4]
        .iter()
        .map(|p| {
            let (r, v) = p.state_at(0.0);
            let el = elements_from_state(flip(r), flip(v), sys.mu).unwrap();
            Planet::orbiting(&p.name, sys.mu, el, Physical { mu: p.mu, radius_km: p.radius_km, safe_radius_km: p.safe_radius * p.radius_km, soi_km: None })
        })
        .collect();
    let mut turned = System::new(sys.mu, bodies);
    turned.pole = [0.0, 0.0, -1.0];
    let (a, b) = (
        search_in(&sys, &prob, None, usize::MAX, &mut Quiet).unwrap(),
        search_in(&turned, &prob, None, usize::MAX, &mut Quiet).unwrap(),
    );
    assert_eq!(a[0].bodies, b[0].bodies);
    assert!((a[0].cost.dv() - b[0].cost.dv()).abs() < 1e-6);
}

#[test]
fn elements_follow_a_state() {
    let mu = 126_686_534.0;
    for (r, v) in [
        ([400_000.0, 100_000.0, 30_000.0], [-3.0, 16.0, 1.0]),
        ([400_000.0, 0.0, 0.0], [0.0, 17.0, 0.0]),
        ([0.0, 500_000.0, 0.0], [15.0, 0.0, 1.0]),
        ([100_000.0, -300_000.0, 200_000.0], [10.0, 3.0, -15.0]),
    ] {
        let el = elements_from_state(r, v, mu).unwrap();
        let p = Planet::orbiting("x", mu, el, Physical { mu: 0.0, radius_km: 0.0, safe_radius_km: 0.0, soi_km: None });
        for days in [0.0, 0.7, 25.0] {
            let (a, b) = p.state_at(days);
            let (c, d) = propagate(r, v, days * DAY_S, mu);
            assert!(dist(a, c) < 1.0 && dist(b, d) < 1e-4, "{days} days: {a:?} vs {c:?}");
        }
    }
    assert!(elements_from_state([1e5, 0.0, 0.0], [0.0, 90.0, 0.0], mu).is_none(), "hyperbolic");
    assert!(elements_from_state([1e5, 0.0, 0.0], [9.0, 0.0, 0.0], mu).is_none(), "straight down");
}

#[test]
fn a_search_can_be_stopped_and_stops_itself() {
    struct After(usize);
    impl Monitor for After {
        fn branch(&mut self, _: &Progress) {}
        fn go_on(&mut self, _: &Progress) -> bool {
            self.0 = self.0.saturating_sub(1);
            self.0 > 0
        }
    }
    let sys = galilean();
    let prob = problem(3, 1, 0.0, 14.0, 3, true, 30.0, 0.05, 0.3);
    assert_eq!(search_in(&sys, &prob, None, usize::MAX, &mut After(50)).unwrap_err(), Stopped::ByMonitor);
    assert_eq!(search_in(&sys, &prob, None, 1 << 20, &mut Quiet).unwrap_err(), Stopped::OutOfMemory);
}

/// Prices that rise with the speed and with the angle to a plane, as a moon's do.
fn arrival(capture: Orbit, target: &Planet, tilt_cost: f64, variety: f64) -> Arrival {
    let (speeds, tilts, top_kms) = (400, 60, 40.0);
    let mut price = Vec::new();
    for i in 0..=speeds {
        for j in 0..=tilts {
            let (x, y) = (i as f64 / speeds as f64, j as f64 / tilts as f64);
            price.push(capture.burn(target, top_kms * x * x) + tilt_cost * y * y);
        }
    }
    Arrival { pole: [0.0, 0.0, 1.0], top_kms, speeds, tilts, price, variety }
}

#[test]
fn a_table_of_the_capture_burn_changes_nothing() {
    let sys = System::solar();
    let prob = problem(2, 4, 10957.5, 11687.5, 2, true, 2500.0, 10.0, 0.15);
    let mut priced = sys.clone();
    priced.arrival = Some(Arc::new(arrival(sys.capture, &sys.bodies[4], 0.0, 0.0)));
    let find = |s: &System| search_in(s, &prob, None, usize::MAX, &mut Quiet).unwrap();
    let (a, b) = (find(&sys), find(&priced));
    assert_eq!(a.len(), b.len());
    for (a, b) in a.iter().zip(&b) {
        assert_eq!(a.bodies, b.bodies);
        assert!((a.cost.score() - b.cost.score()).abs() < 2e-3, "{} and {}", a.cost.score(), b.cost.score());
    }
}

#[test]
fn a_priced_arrival_finds_the_cheapest_route() {
    let sys = System::solar();
    let prob = problem(2, 5, 9800.0, 11000.0, 2, true, 4000.0, 12.0, 0.15);
    let mut priced = sys.clone();
    let table = arrival(sys.capture, &sys.bodies[5], 40.0, 0.0);
    priced.arrival = Some(Arc::new(table.clone()));
    let find = |s: &System| search_in(s, &prob, None, usize::MAX, &mut Quiet).unwrap();
    // What the plain search finds, at its real price, is never cheaper.
    let real = |r: &Route| prob.route_cost(&priced, &r.bodies, &r.dates).unwrap().score();
    let before = find(&sys).iter().map(real).fold(f64::INFINITY, f64::min);
    let after = find(&priced);
    assert!(after[0].cost.score() < before - 0.01, "{} from {before}", after[0].cost.score());
    assert!(after.windows(2).all(|w| w[0].cost.score() <= w[1].cost.score() + 1e-6));

    // The same with other directions beside them.
    priced.arrival = Some(Arc::new(Arrival { variety: 0.2, ..table }));
    let more = find(&priced);
    assert!((more[0].cost.score() - after[0].cost.score()).abs() < 1e-9);
    assert!(more.len() > after.len(), "no other arrivals");
    let into = |r: &Route| prob.route(&priced, &r.bodies, &r.dates).unwrap().1.last().unwrap().vinf_in();
    for r in &more {
        let same: Vec<_> = more.iter().filter(|o| o.bodies == r.bodies).collect();
        assert!(same.len() <= 3);
        for o in same.iter().filter(|o| o.dates != r.dates) {
            let (a, b) = (into(r), into(o));
            let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
            let len = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            assert!((dot / (len(a) * len(b))).acos() >= 0.2 - 1e-6);
        }
    }
}
