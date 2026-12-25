//! The JavaScript interface: what wasm-bindgen exports beyond the types and functions that carry
//! the attribute themselves.

use wasm_bindgen::prelude::*;

use crate::bodies::{planets, Planet};
use crate::lambert::{conic_xy, lambert, transfer_angle};
use crate::mga::{search_reporting, Problem, Progress};
use crate::mga1dsm::Refiner;
use crate::{Transfer, AU_KM, DAY_S, MU_SUN_KM};

#[wasm_bindgen]
impl Transfer {
    #[wasm_bindgen(getter, js_name = total)]
    pub fn js_total(&self) -> f64 {
        self.total()
    }
}

#[wasm_bindgen]
impl Planet {
    /// Orbital period, days.
    #[wasm_bindgen(getter, js_name = period_days)]
    pub fn js_period_days(&self) -> f64 {
        self.period_days()
    }
}

#[wasm_bindgen]
impl Refiner {
    /// `bodies` and `dates` (days after J2000) are a route-finder route; the other arguments are
    /// the search settings it was found with (`time_cost` in m/s per year). `seed` sets the
    /// island's random stream.
    #[wasm_bindgen(constructor)]
    #[allow(clippy::too_many_arguments)]
    pub fn js_new(
        bodies: Vec<u32>,
        dates: Vec<f64>,
        launch_start: f64,
        launch_end: f64,
        capture: bool,
        time_cost: f64,
        max_tof: f64,
        step: f64,
        seed: u64,
    ) -> Refiner {
        Refiner::new(bodies, dates, launch_start, launch_end, capture, time_cost, max_tof, step, seed)
    }

    /// Runs up to `generations` more generations. A round ends after 500 generations or when the
    /// population collapses; the next one redraws every F and CR, as pygmo does between evolves.
    #[wasm_bindgen(js_name = evolve)]
    pub fn js_evolve(&mut self, generations: usize) {
        self.evolve(generations)
    }

    #[wasm_bindgen(getter, js_name = generation)]
    pub fn js_generation(&self) -> usize {
        self.generation()
    }

    #[wasm_bindgen(getter, js_name = evaluations)]
    pub fn js_evaluations(&self) -> usize {
        self.evaluations()
    }

    /// Rounds completed.
    #[wasm_bindgen(getter, js_name = rounds)]
    pub fn js_rounds(&self) -> usize {
        self.rounds()
    }

    /// Best score so far (Δv plus flight-time cost), m/s.
    #[wasm_bindgen(getter, js_name = best_score)]
    pub fn js_best_score(&self) -> f64 {
        self.best_score()
    }

    /// The seed converted from the route, as a chromosome.
    #[wasm_bindgen(getter, js_name = seed)]
    pub fn js_seed(&self) -> Vec<f64> {
        self.seed()
    }

    #[wasm_bindgen(getter, js_name = best)]
    pub fn js_best(&self) -> Vec<f64> {
        self.best()
    }

    /// Breakdown and drawing of chromosome `x`, with `n + 1` points per coast and per arc.
    #[wasm_bindgen(js_name = describe)]
    pub fn js_describe(&self, x: Vec<f64>, n: usize) -> Option<crate::mga1dsm::Trajectory> {
        self.describe(x, n)
    }
}

/// A route found by `find_routes`, for the interface. Costs in m/s.
#[wasm_bindgen(getter_with_clone)]
pub struct FoundRoute {
    /// Planet indices into `planets()`, departure first.
    pub bodies: Vec<u32>,
    /// Encounter dates, days after J2000.
    pub dates: Vec<f64>,
    /// Launch energy, km²/s².
    pub c3: f64,
    pub departure: f64,
    pub flybys: Vec<f64>,
    pub arrival: f64,
    /// Departure + flybys + arrival.
    pub dv: f64,
    /// Δv plus the flight-time penalty: what the search ranks by.
    pub score: f64,
}

/// Searches flyby sequences from planet `from` to `to` (indices into `planets()`). Dates are days
/// after J2000; `time_cost` is m/s per year of flight. `flybys` fixes the planets flown past (empty
/// to search for the best sequence); with it fixed, the best route in each launch window comes
/// back instead. `progress` is called with a status string.
#[wasm_bindgen]
#[allow(clippy::too_many_arguments)]
pub fn find_routes(
    from: usize,
    to: usize,
    launch_start: f64,
    launch_end: f64,
    max_flybys: usize,
    capture: bool,
    time_cost: f64,
    max_tof: f64,
    step: f64,
    margin: f64,
    flybys: Vec<u32>,
    progress: &js_sys::Function,
) -> Vec<FoundRoute> {
    let fixed = !flybys.is_empty();
    let prob = Problem {
        from,
        to,
        launch_start,
        launch_end,
        max_flybys,
        capture,
        time_cost: time_cost / 1000.0 / 365.25,
        max_tof,
        step,
        margin,
    };
    let names: Vec<String> = planets().iter().map(|p| p.name.chars().next().unwrap().to_string()).collect();
    let mut report = |p: &Progress| {
        let seq: String = p.current.iter().map(|&k| names[k].as_str()).collect::<Vec<_>>().join("-");
        let best = if p.best.is_finite() { format!("{:.0} m/s", p.best * 1000.0) } else { "none yet".into() };
        let msg = format!(
            "{seq} · {} branches, {} pruned, {} sequences · {} Lambert arcs · best score {best}",
            p.nodes, p.pruned, p.sequences, p.lambert
        );
        let _ = progress.call1(&JsValue::NULL, &JsValue::from_str(&msg));
    };
    let only: Option<Vec<usize>> = fixed.then(|| flybys.iter().map(|&b| b as usize).chain([to]).collect());
    search_reporting(&prob, only.as_deref(), &mut report)
        .into_iter()
        .map(|r| FoundRoute {
            bodies: r.bodies.iter().map(|&b| b as u32).collect(),
            c3: r.cost.vinf_launch.powi(2),
            departure: r.cost.departure * 1000.0,
            flybys: r.cost.flybys.iter().map(|v| v * 1000.0).collect(),
            arrival: r.cost.arrival * 1000.0,
            dv: r.cost.dv() * 1000.0,
            score: r.cost.score() * 1000.0,
            dates: r.dates,
        })
        .collect()
}

/// Points along each leg of a route (`n + 1` per leg, legs one after another), interleaved x, y in AU.
#[wasm_bindgen]
pub fn route_xy(bodies: Vec<u32>, dates: Vec<f64>, n: usize) -> Vec<f64> {
    let ps = planets();
    let mut xy = Vec::new();
    for k in 0..bodies.len() - 1 {
        let (r1, _) = ps[bodies[k] as usize].state_at(dates[k]);
        let (r2, _) = ps[bodies[k + 1] as usize].state_at(dates[k + 1]);
        let tof = (dates[k + 1] - dates[k]) * DAY_S;
        match lambert(r1, r2, tof, MU_SUN_KM) {
            Some((v1, _)) => xy.extend(conic_xy(r1, v1, transfer_angle(r1, r2), MU_SUN_KM, n).into_iter().map(|c| c / AU_KM)),
            None => xy.extend(std::iter::repeat(f64::NAN).take(2 * (n + 1))),
        }
    }
    xy
}
