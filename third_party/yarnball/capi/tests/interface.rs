//! The C interface as a caller sees it: same answers as the engine, and no way to hurt it.

use std::ptr::{null, null_mut};
use std::sync::Mutex;
use std::thread;
use std::time::{Duration, Instant};

use engine::mga::{search, Problem};
use engine::sade::Rng;
use engine::DAY_S;
use yarnball::*;

/// These tests count live handles, so they take turns.
static TURN: Mutex<()> = Mutex::new(());

fn error() -> String {
    let mut b = [0 as std::ffi::c_char; 256];
    let n = unsafe { yb_last_error(b.as_mut_ptr(), b.len()) };
    b[..n.min(256) - 1].iter().map(|&c| c as u8 as char).collect()
}

fn solar() -> u64 {
    let mut s = 0;
    assert_eq!(unsafe { yb_system_solar(&mut s) }, OK);
    s
}

fn earth_jupiter() -> ProblemDesc {
    ProblemDesc {
        from: 2,
        to: 4,
        max_flybys: 2,
        capture: 1,
        launch_start: 10957.5 * DAY_S,
        launch_end: 11687.5 * DAY_S,
        max_tof: 2500.0 * DAY_S,
        step: 10.0 * DAY_S,
        margin: 0.15,
        capture_e: 0.9,
        ..Default::default()
    }
}

#[test]
fn same_routes_as_the_engine() {
    let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
    let before = yb_live_handles();
    let sys = solar();
    let desc = earth_jupiter();
    let (mut list, mut count) = (0, 0);
    assert_eq!(unsafe { yb_search(sys, &desc, null(), 0, 0, &mut list) }, OK);
    assert_eq!(unsafe { yb_routes_count(list, &mut count) }, OK);
    let prob = Problem {
        from: 2, to: 4, launch_start: 10957.5, launch_end: 11687.5, max_flybys: 2, capture: true, time_cost: 0.0,
        max_tof: 2500.0, step: 10.0, margin: 0.15,
    };
    let want = search(&prob, &mut |_| {});
    assert_eq!(count as usize, want.len());
    for (k, w) in want.iter().enumerate() {
        let (mut r, mut legs) = (RouteDesc::default(), [LegDesc::default(); MAX_ROUTE]);
        assert_eq!(unsafe { yb_routes_get(list, k as u32, &mut r, legs.as_mut_ptr(), legs.len()) }, OK);
        assert_eq!(r.bodies as usize, w.bodies.len());
        assert!((r.total_dv / 1000.0 - w.cost.dv()).abs() < 1e-9);
        assert!((r.depart / DAY_S - w.dates[0]).abs() < 1e-9);
        assert_eq!(legs[0].body_from, 2);
        assert_eq!(legs[r.bodies as usize - 2].body_to, 4);
        // The same route computed from its dates.
        let bodies: Vec<u32> = w.bodies.iter().map(|&b| b as u32).collect();
        let dates: Vec<f64> = w.dates.iter().map(|d| d * DAY_S).collect();
        let mut again = RouteDesc::default();
        let status = unsafe { yb_route_compute(sys, &desc, bodies.as_ptr(), dates.as_ptr(), dates.len(), &mut again, null_mut(), 0) };
        assert_eq!(status, OK, "{}", error());
        assert!((again.total_dv - r.total_dv).abs() < 1e-6);
        // Too small a buffer is refused, not overrun.
        assert_eq!(unsafe { yb_routes_get(list, k as u32, &mut r, legs.as_mut_ptr(), 0) }, BUFFER_TOO_SMALL);
    }
    let mut r = RouteDesc::default();
    assert_eq!(unsafe { yb_routes_get(list, count, &mut r, null_mut(), 0) }, BAD_ARGUMENT);
    assert_eq!(yb_free(list), OK);
    assert_eq!(yb_free(list), BAD_HANDLE);
    assert_eq!(yb_free(sys), OK);
    assert_eq!(unsafe { yb_search(sys, &desc, null(), 0, 0, &mut list) }, BAD_HANDLE);
    assert_eq!(yb_live_handles(), before);
}

#[test]
fn bad_input_is_refused() {
    let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
    let sys = solar();
    let mut out = 0;
    let good = earth_jupiter();
    let run = |d: ProblemDesc| {
        let mut out = 0;
        let status = unsafe { yb_search(sys, &d, null(), 0, 0, &mut out) };
        assert_eq!(out, 0);
        (status, error())
    };
    let bad = |d: ProblemDesc, about: &str| {
        let (status, message) = run(d);
        assert_eq!(status, BAD_ARGUMENT, "{about}");
        assert!(message.contains(about), "{message:?} doesn't mention {about:?}");
    };
    bad(ProblemDesc { from: 99, ..good }, "not one of the 8 bodies");
    bad(ProblemDesc { to: u32::MAX, ..good }, "not one of the 8 bodies");
    bad(ProblemDesc { to: 2, ..good }, "same body");
    bad(ProblemDesc { launch_start: f64::NAN, ..good }, "finite");
    bad(ProblemDesc { max_tof: f64::INFINITY, ..good }, "finite");
    bad(ProblemDesc { launch_end: 0.0, ..good }, "launch window");
    bad(ProblemDesc { step: 0.0, ..good }, "positive");
    bad(ProblemDesc { step: 1.0, ..good }, "grid dates");
    bad(ProblemDesc { step: 1e-300, ..good }, "grid dates");
    bad(ProblemDesc { step: good.max_tof, ..good }, "two steps");
    bad(ProblemDesc { time_cost: -1.0, ..good }, "negative");
    bad(ProblemDesc { max_flybys: 1000, ..good }, "flybys");
    bad(ProblemDesc { parking_radius: 1000.0, ..good }, "underground");
    bad(ProblemDesc { parking_e: 1.5, ..good }, "elliptical");
    bad(ProblemDesc { capture_radius: f64::NAN, ..good }, "finite");
    let (status, message) = run(ProblemDesc { max_memory: 1_100_000, ..good });
    assert_eq!(status, OUT_OF_MEMORY);
    assert!(message.contains("1 MB"), "{message}");

    unsafe {
        assert_eq!(yb_search(sys, null(), null(), 0, 0, &mut out), NULL_POINTER);
        assert_eq!(yb_search(sys, &good, null(), 0, 0, null_mut()), NULL_POINTER);
        assert_eq!(yb_search(sys, &good, null(), 3, 0, &mut out), NULL_POINTER);
        assert_eq!(yb_search(sys, &good, [1u32; 50].as_ptr(), 50, 0, &mut out), BAD_ARGUMENT);
        assert_eq!(yb_search(sys, &good, [1u32, 77, 4].as_ptr(), 3, 0, &mut out), BAD_ARGUMENT);
        assert_eq!(yb_search(sys, &good, [1u32, 1].as_ptr(), 2, 0, &mut out), BAD_ARGUMENT, "must end at the target");
        assert_eq!(yb_search(sys, &good, null(), 0, sys, &mut out), BAD_HANDLE, "a system is no monitor");
        assert_eq!(yb_search(0, &good, null(), 0, 0, &mut out), BAD_HANDLE);

        let dates = [10977.5 * DAY_S, 11837.5 * DAY_S];
        let refine = |bodies: &[u32], dates: &[f64]| {
            let mut out = 0;
            yb_refiner_create(sys, &good, bodies.as_ptr(), dates.as_ptr(), dates.len(), 1, &mut out)
        };
        assert_eq!(refine(&[2, 4], &[dates[1], dates[0]]), BAD_ARGUMENT);
        assert_eq!(refine(&[2, 4], &[dates[0], f64::NAN]), BAD_ARGUMENT);
        assert_eq!(refine(&[2], &dates[..1]), BAD_ARGUMENT);
        assert_eq!(refine(&[2, 2], &dates), BAD_ARGUMENT);
        assert_eq!(refine(&[1, 4], &dates), BAD_ARGUMENT);

        let (mut r, mut v) = (Vec3::default(), Vec3::default());
        assert_eq!(yb_system_state(sys, 8, 0.0, &mut r, &mut v), BAD_ARGUMENT);
        assert_eq!(yb_system_state(sys, 0, f64::NAN, &mut r, &mut v), BAD_ARGUMENT);

        let grid = GridDesc { from: 2, to: 3, n_dep: 10, n_tof: 10, dep_start: 0.0, dep_end: 1e7, tof_min: 1e7, tof_max: 2e7 };
        let mut a = [0.0; 100];
        let mut b = [0.0; 100];
        let mut chop = |g: GridDesc, n: usize| yb_porkchop(sys, &g, 0, a.as_mut_ptr(), b.as_mut_ptr(), n);
        assert_eq!(chop(grid, 100), OK);
        assert_eq!(chop(grid, 99), BUFFER_TOO_SMALL);
        assert_eq!(chop(GridDesc { n_dep: u32::MAX, n_tof: u32::MAX, ..grid }, 100), BAD_ARGUMENT);
        assert_eq!(chop(GridDesc { n_dep: 0, ..grid }, 100), BAD_ARGUMENT);
        assert_eq!(chop(GridDesc { tof_min: 0.0, ..grid }, 100), BAD_ARGUMENT);
        assert_eq!(chop(GridDesc { to: 2, ..grid }, 100), BAD_ARGUMENT);

        let orbit = Elements { semi_major_axis: 1e9, ..Default::default() };
        let body = Body { orbit, mu: 1e12, radius: 1e6, safe_radius: 1.1e6, soi: 0.0 };
        let make = |b: Body, mu: f64| {
            let mut out = 0;
            let status = yb_system_create(mu, null(), &b, 1, &mut out);
            if status == OK {
                assert_eq!(yb_free(out), OK);
            }
            status
        };
        assert_eq!(make(body, 1e17), OK);
        assert_eq!(make(body, f64::NAN), BAD_ARGUMENT);
        assert_eq!(make(body, 1e11), BAD_ARGUMENT, "heavier than its centre");
        assert_eq!(make(Body { safe_radius: 0.5e6, ..body }, 1e17), BAD_ARGUMENT);
        assert_eq!(make(Body { mu: -1.0, ..body }, 1e17), BAD_ARGUMENT);
        assert_eq!(make(Body { orbit: Elements { eccentricity: 1.0, ..orbit }, ..body }, 1e17), BAD_ARGUMENT);
        assert_eq!(make(Body { orbit: Elements { inclination: f64::NAN, ..orbit }, ..body }, 1e17), BAD_ARGUMENT);
        assert_eq!(yb_system_create(1e17, null(), null(), 1, &mut out), NULL_POINTER);
        assert_eq!(yb_system_create(1e17, null(), &body, 0, &mut out), BAD_ARGUMENT);
        assert_eq!(yb_system_create(1e17, null(), &body, usize::MAX, &mut out), BAD_ARGUMENT);
        assert_eq!(yb_system_create(1e17, &Vec3::default(), &body, 1, &mut out), BAD_ARGUMENT);
    }
    assert_eq!(yb_free(sys), OK);
}

#[test]
fn cancel_from_another_thread() {
    let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
    let before = yb_live_handles();
    let sys = solar();
    let mut m = 0;
    assert_eq!(unsafe { yb_monitor_create(&mut m) }, OK);
    let work = thread::spawn(move || {
        // Minutes of work if left alone.
        let long = ProblemDesc { to: 7, max_flybys: 6, step: 5.0 * DAY_S, max_tof: 9000.0 * DAY_S, margin: 5.0, ..earth_jupiter() };
        let mut out = 0;
        (unsafe { yb_search(sys, &long, null(), 0, m, &mut out) }, out)
    });
    thread::sleep(Duration::from_millis(400));
    let mut p = ProgressDesc::default();
    assert_eq!(unsafe { yb_monitor_read(m, &mut p) }, OK);
    assert!(p.arcs > 0 && p.share < 1.0);
    // The system can go while the search still uses it.
    assert_eq!(yb_free(sys), OK);
    let asked = Instant::now();
    assert_eq!(yb_monitor_cancel(m), OK);
    assert_eq!(work.join().unwrap(), (CANCELLED, 0));
    assert!(asked.elapsed() < Duration::from_millis(500), "took {:?} to stop", asked.elapsed());
    assert_eq!(yb_free(m), OK);
    assert_eq!(yb_live_handles(), before);
}

#[test]
fn refines_and_refuses_two_threads_at_once() {
    let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
    let sys = solar();
    let desc = earth_jupiter();
    let bodies = [2u32, 3, 4];
    let dates = [11377.5 * DAY_S, 11467.5 * DAY_S, 12377.5 * DAY_S];
    let mut r = 0;
    assert_eq!(unsafe { yb_refiner_create(sys, &desc, bodies.as_ptr(), dates.as_ptr(), 3, 1, &mut r) }, OK, "{}", error());
    let mut first = Refinement::default();
    assert_eq!(unsafe { yb_refiner_evolve(r, 1000, 0, &mut first) }, OK);
    assert_eq!(first.generations, 1000);
    assert!(first.best_score < first.seed_score, "{first:?}");
    let mut m = 0;
    unsafe { yb_monitor_create(&mut m) };
    let work = thread::spawn(move || unsafe { yb_refiner_evolve(r, u32::MAX, m, null_mut()) });
    thread::sleep(Duration::from_millis(100));
    assert_eq!(unsafe { yb_refiner_evolve(r, 1, 0, null_mut()) }, BUSY);
    yb_monitor_cancel(m);
    assert_eq!(work.join().unwrap(), CANCELLED);
    let (mut route, mut legs) = (RouteDesc::default(), [LegDesc::default(); 2]);
    assert_eq!(unsafe { yb_refiner_best(r, &mut route, legs.as_mut_ptr(), 2) }, OK);
    assert!(route.score <= first.best_score);
    assert!((route.departure_dv + route.burn_dv + route.arrival_dv - route.total_dv).abs() < 1e-6);
    for h in [m, r, sys] {
        assert_eq!(yb_free(h), OK);
    }
}

#[test]
fn random_systems_never_break_it() {
    let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
    let before = yb_live_handles();
    let mut rng = Rng::new(11);
    let (mut searched, mut found, mut refined) = (0, 0, 0);
    for case in 0..150 {
        // From a small moon's satellites to a star's planets, with odd orbits among them.
        let mu = 10f64.powf(9.0 + 12.0 * rng.f64());
        let scale = 10f64.powf(6.5 + 0.3 * (mu.log10() - 9.0) + rng.f64());
        let n = 2 + rng.below(5);
        let bodies: Vec<Body> = (0..n)
            .map(|_| {
                let a = scale * 10f64.powf(rng.f64());
                let craft = rng.f64() < 0.2;
                let radius = if craft { 0.0 } else { a * 10f64.powf(-1.5 - 2.0 * rng.f64()) };
                Body {
                    orbit: Elements {
                        semi_major_axis: a,
                        eccentricity: if rng.f64() < 0.2 { 0.95 * rng.f64() } else { 0.05 * rng.f64() },
                        inclination: if rng.f64() < 0.1 { 3.1 * rng.f64() } else { 0.1 * rng.f64() },
                        raan: 6.28 * rng.f64(),
                        arg_periapsis: 6.28 * rng.f64(),
                        mean_anomaly: 6.28 * rng.f64(),
                        ..Default::default()
                    },
                    mu: if craft { 0.0 } else { mu * 10f64.powf(-2.0 - 5.0 * rng.f64()) },
                    radius,
                    safe_radius: radius * 1.1,
                    soi: 0.0,
                }
            })
            .collect();
        let mut sys = 0;
        assert_eq!(unsafe { yb_system_create(mu, null(), bodies.as_ptr(), n, &mut sys) }, OK, "{}", error());
        let period = std::f64::consts::TAU * (bodies[0].orbit.semi_major_axis.powi(3) / mu).sqrt();
        let desc = ProblemDesc {
            from: 0,
            to: 1,
            max_flybys: rng.below(3) as u32,
            capture: rng.below(2) as u32,
            launch_start: period * (rng.f64() - 0.5),
            launch_end: period * (0.5 + rng.f64()),
            max_tof: period * (0.5 + 3.0 * rng.f64()),
            step: period / (15.0 + 25.0 * rng.f64()),
            time_cost: if rng.f64() < 0.3 { 1e-6 } else { 0.0 },
            margin: rng.f64(),
            max_memory: 64 << 20,
            ..Default::default()
        };
        let mut list = 0;
        let status = unsafe { yb_search(sys, &desc, null(), 0, 0, &mut list) };
        assert!(status == OK || status == OUT_OF_MEMORY, "case {case}: {status} {}", error());
        if status == OK {
            searched += 1;
            let mut count = 0;
            unsafe { yb_routes_count(list, &mut count) };
            for k in 0..count.min(2) {
                found += 1;
                let (mut r, mut legs) = (RouteDesc::default(), [LegDesc::default(); MAX_ROUTE]);
                assert_eq!(unsafe { yb_routes_get(list, k, &mut r, legs.as_mut_ptr(), legs.len()) }, OK);
                let legs = &legs[..r.bodies as usize - 1];
                assert!(r.total_dv.is_finite() && r.total_dv >= 0.0);
                let names: Vec<u32> = legs.iter().map(|l| l.body_from).chain([1]).collect();
                let dates: Vec<f64> = legs.iter().map(|l| l.depart).chain([r.arrive]).collect();
                let mut f = 0;
                let status = unsafe { yb_refiner_create(sys, &desc, names.as_ptr(), dates.as_ptr(), dates.len(), 1, &mut f) };
                assert_eq!(status, OK, "case {case}: {}", error());
                let mut done = Refinement::default();
                assert_eq!(unsafe { yb_refiner_evolve(f, 30, 0, &mut done) }, OK, "case {case}: {}", error());
                assert!(done.best_score <= done.seed_score);
                refined += 1;
                yb_free(f);
            }
            yb_free(list);
        }
        yb_free(sys);
    }
    assert!(searched > 100 && found > 50 && refined == found, "{searched} searched, {found} routes, {refined} refined");
    assert_eq!(yb_live_handles(), before);
}

#[test]
fn arrival_prices() {
    let _turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
    let sys = solar();
    let (bodies, dates) = ([2u32, 4], [11000.0 * DAY_S, 12000.0 * DAY_S]);
    let price = [1000.0f64; 6];
    let good = ProblemDesc {
        arrival_dv: price.as_ptr(),
        arrival_speeds: 2,
        arrival_tilts: 1,
        arrival_top_speed: 30000.0,
        arrival_pole: Vec3 { x: 0.0, y: 0.0, z: 2.0 },
        ..earth_jupiter()
    };
    let compute = |desc: &ProblemDesc| {
        let mut route = RouteDesc::default();
        let status = unsafe { yb_route_compute(sys, desc, bodies.as_ptr(), dates.as_ptr(), 2, &mut route, null_mut(), 0) };
        (status, route)
    };
    let (status, route) = compute(&good);
    assert_eq!(status, OK, "{}", error());
    assert!((route.arrival_dv - 1000.0).abs() < 1e-6);
    // The refiner pays it too, and has its own copy.
    let mut refiner = 0;
    {
        let gone = vec![500.0f64; 6];
        let desc = ProblemDesc { arrival_dv: gone.as_ptr(), ..good };
        assert_eq!(unsafe { yb_refiner_create(sys, &desc, bodies.as_ptr(), dates.as_ptr(), 2, 1, &mut refiner) }, OK, "{}", error());
    }
    let mut best = RouteDesc::default();
    assert_eq!(unsafe { yb_refiner_evolve(refiner, 20, 0, null_mut()) }, OK);
    assert_eq!(unsafe { yb_refiner_best(refiner, &mut best, null_mut(), 0) }, OK);
    assert!((best.arrival_dv - 500.0).abs() < 1e-6);
    assert_eq!(yb_free(refiner), OK);

    let odd = [1000.0, f64::NAN, 0.0, 0.0, 0.0, 0.0];
    for bad in [
        ProblemDesc { capture: 0, ..good },
        ProblemDesc { arrival_speeds: 0, ..good },
        ProblemDesc { arrival_tilts: u32::MAX, ..good },
        ProblemDesc { arrival_top_speed: 0.0, ..good },
        ProblemDesc { arrival_pole: Vec3::default(), ..good },
        ProblemDesc { arrival_variety: -1.0, ..good },
        ProblemDesc { arrival_dv: odd.as_ptr(), ..good },
    ] {
        assert_eq!(compute(&bad).0, BAD_ARGUMENT);
    }
    assert_eq!(yb_free(sys), OK);
}
