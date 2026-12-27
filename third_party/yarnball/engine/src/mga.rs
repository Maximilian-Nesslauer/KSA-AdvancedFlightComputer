//! Flyby-sequence search: which planets to fly past, and when, from a departure planet to a target.
//!
//! Model (ported from the pykep prototype `mga_dp_search.py`): each leg is a Lambert arc between two
//! planet encounters, fixed by its two dates. Costs are the burn out of a 200 km parking orbit, a
//! powered-flyby burn wherever gravity alone can't turn the incoming v∞ into the outgoing one
//! (pykep's `fb_vel` model), an optional capture burn, and an optional cost per day of flight.
//!
//! Every cost depends only on neighbouring encounters, so for a fixed sequence dynamic programming
//! on a date grid finds the cheapest route exactly: per leg it keeps only the cheapest way found to
//! reach it. Sequences form a tree (each prefix's DP table extends to all its children), searched
//! depth first with leg tables shared between sequences. A branch is pruned once everything in it
//! already costs more than the best complete route plus a margin.

use std::collections::HashMap;

use crate::bodies::Planet;
use crate::lambert::{dot, norm, sub, V3};
use crate::system::System;
use crate::{AU_KM, DAY_S};

/// Most routes of one sequence kept for their other directions of arrival.
pub const OTHER_ARRIVALS: usize = 2;
/// These cost at most this fraction more than the best of the sequence.
pub const OTHER_ARRIVALS_MARGIN: f64 = 0.05;
/// Parking orbit altitude for the departure burn, km.
pub const PARKING_ALT_KM: f64 = 200.0;
/// Eccentricity of the capture orbit (periapsis at the planet's lowest flyby altitude).
pub const CAPTURE_E: f64 = 0.9;
/// Heliocentric speed assumed for the quickest legs between different planets, km/s.
pub const FAST_TRANSFER_KMS: f64 = 30.0;
/// Routes launching closer together than this count as the same launch window, days.
pub const DISTINCT_LAUNCH_DAYS: f64 = 180.0;
/// For a fixed sequence, how many launch windows to report.
pub const FIXED_SEQUENCE_WINDOWS: usize = 5;
/// Most grid dates a search may have.
pub const MAX_GRID: usize = 20_000;
/// Most flybys on one route.
pub const MAX_FLYBYS: usize = 12;
/// Tables a search may hold unless told otherwise, bytes.
pub const DEFAULT_MEMORY: usize = 1 << 30;
/// For a fixed sequence, report launch windows within this fraction of the best one. Wider than
/// the margin between sequences; it also drops "windows" that are just the edge of the date range.
pub const FIXED_SEQUENCE_MARGIN: f64 = 0.5;

/// Largest turn of v∞ (radians) gravity alone gives at the lowest allowed periapsis.
pub fn max_turn(p: &Planet, vinf: f64) -> f64 {
    let rp = p.safe_radius * p.radius_km;
    2.0 * (1.0 / (1.0 + rp * vinf * vinf / p.mu)).asin()
}

/// Powered-flyby burn at `p` turning incoming v∞ `vin` into outgoing `vout`, km/s (as pykep.fb_vel).
pub fn flyby_dv(vin: V3, vout: V3, p: &Planet) -> f64 {
    let (n1, n2) = (norm(vin), norm(vout));
    flyby_dv_with(vin, n1, max_turn(p, n1), vout, n2)
}

/// `flyby_dv` with the norms and maximum turn precomputed.
fn flyby_dv_with(vin: V3, n1: f64, alpha_max: f64, vout: V3, n2: f64) -> f64 {
    let c = ((vin[0] * vout[0] + vin[1] * vout[1] + vin[2] * vout[2]) / (n1 * n2)).clamp(-1.0, 1.0);
    let excess = (c.acos() - alpha_max).max(0.0);
    (n1 * n1 + n2 * n2 - 2.0 * n1 * n2 * excess.cos()).max(0.0).sqrt()
}

/// What to search for.
#[derive(Clone, Debug)]
pub struct Problem {
    /// Planet indices into `System::bodies` (`planets()` for the solar system).
    pub from: usize,
    pub to: usize,
    /// Launch window, days after J2000.
    pub launch_start: f64,
    pub launch_end: f64,
    pub max_flybys: usize,
    /// Capture at the target (true) or fly past it (false).
    pub capture: bool,
    /// Cost of flight time, km/s per day.
    pub time_cost: f64,
    /// Longest leg, and the latest arrival after the launch window closes, days.
    pub max_tof: f64,
    /// Date grid step, days.
    pub step: f64,
    /// Keep routes within this fraction of the best score.
    pub margin: f64,
}

/// Cost breakdown of a route, km/s.
#[derive(Clone, Debug)]
pub struct Cost {
    pub vinf_launch: f64,
    pub vinf_arrive: f64,
    pub departure: f64,
    pub flybys: Vec<f64>,
    pub arrival: f64,
    /// Flight-time penalty, in the same units.
    pub time: f64,
}

impl Cost {
    /// Spacecraft and launch Δv, without the time penalty.
    pub fn dv(&self) -> f64 {
        self.departure + self.flybys.iter().sum::<f64>() + self.arrival
    }

    /// What the search minimises.
    pub fn score(&self) -> f64 {
        self.dv() + self.time
    }
}

#[derive(Clone, Debug)]
pub struct Route {
    pub bodies: Vec<usize>,
    /// Encounter dates, days after J2000.
    pub dates: Vec<f64>,
    pub cost: Cost,
    /// Score as the grid search computed it (single precision), km/s.
    pub grid_score: f64,
}

impl Problem {
    /// Allowed duration of a leg from planet `a` to `b`, days, from their orbital periods. `None` if
    /// no duration fits.
    pub fn leg_bounds(&self, sys: &System, a: usize, b: usize) -> Option<(f64, f64)> {
        let (pa, pb) = (&sys.bodies[a], &sys.bodies[b]);
        let (lo, hi) = if a == b {
            let p = pa.period_days();
            (0.6 * p, 2.2 * p)
        } else {
            // Shortest: a quarter of the Hohmann time, or crossing the gap between the orbits at
            // the fast transfer speed, whichever is shorter. Flyby-boosted outer legs are far quicker
            // than Hohmann: Voyager 2 took 3.6 years from Uranus to Neptune, against 61.
            let hohmann = sys.hohmann_days(a, b);
            let crossing = (pa.a_au - pb.a_au).abs() * AU_KM / sys.fast_transfer_kms(a, b) / DAY_S;
            ((0.25 * hohmann).min(crossing), 1.5 * hohmann)
        };
        let (lo, hi) = (lo.max(self.step), hi.min(self.max_tof));
        (hi > lo + self.step).then_some((lo, hi))
    }

    /// Cost of flying `bodies` with encounters on `dates`. `None` if a leg has no Lambert solution.
    pub fn route_cost(&self, sys: &System, bodies: &[usize], dates: &[f64]) -> Option<Cost> {
        self.route(sys, bodies, dates).map(|(cost, _)| cost)
    }

    /// Cost and legs of flying `bodies` with encounters on `dates`.
    pub fn route(&self, sys: &System, bodies: &[usize], dates: &[f64]) -> Option<(Cost, Vec<Leg>)> {
        let ps = &sys.bodies;
        let n = bodies.len() - 1;
        let states: Vec<_> = bodies.iter().zip(dates).map(|(&b, &t)| ps[b].state_at(t)).collect();
        let mut legs: Vec<Leg> = Vec::with_capacity(n);
        for k in 0..n {
            let tof = dates[k + 1] - dates[k];
            if tof <= 0.0 {
                return None;
            }
            let ((r1, vp1), (r2, vp2)) = (states[k], states[k + 1]);
            let (v1, v2) = sys.lambert(r1, r2, tof * DAY_S)?;
            let flyby = legs.last().map(|l| Flyby::powered(l.vinf_in(), sub(v1, vp1), &ps[bodies[k]]));
            legs.push(Leg {
                depart: dates[k],
                arrive: dates[k + 1],
                burn: dates[k],
                r1,
                vp1,
                v1,
                r_burn: r1,
                v_before: v1,
                v_after: v1,
                r2,
                vp2,
                v2,
                flyby,
            });
        }
        let vinf_launch = norm(legs[0].vinf_out());
        let vinf_arrive = norm(legs[n - 1].vinf_in());
        let cost = Cost {
            vinf_launch,
            vinf_arrive,
            departure: sys.parking.burn(&ps[bodies[0]], vinf_launch),
            flybys: legs.iter().filter_map(|l| l.flyby.as_ref().map(|f| f.dv)).collect(),
            arrival: if self.capture { sys.capture_dv(&ps[bodies[n]], legs[n - 1].vinf_in()) } else { 0.0 },
            time: self.time_cost * (dates[n] - dates[0]),
        };
        Some((cost, legs))
    }

    /// Planets worth flying past: none further out than the departure or target, not the target
    /// itself, and none too weak to matter unless the route starts there.
    fn candidates(&self, sys: &System) -> Vec<usize> {
        let ps = &sys.bodies;
        let reach = ps[self.from].a_au.max(ps[self.to].a_au) * 1.05;
        let helps = |k: usize| sys.worth_flying_past(k) || (k == self.from && ps[k].can_be_flown_past());
        (0..ps.len()).filter(|&k| k != self.to && ps[k].a_au <= reach && helps(k)).collect()
    }

    /// Launch dates and encounter dates on the grid.
    fn grid(&self) -> (usize, usize) {
        let count = |days: f64| (days / self.step).floor() as usize + 1;
        (count(self.launch_end - self.launch_start), count(self.launch_end + self.max_tof - self.launch_start))
    }

    /// Why this can't be searched in `sys` (along `sequence`, if fixed), if it can't.
    pub fn check(&self, sys: &System, sequence: Option<&[usize]>) -> Result<(), String> {
        let n = sys.bodies.len();
        if self.from >= n || self.to >= n {
            return Err(format!("departure {} or target {} is not one of the {n} bodies", self.from, self.to));
        }
        let finite = [self.launch_start, self.launch_end, self.max_tof, self.step, self.time_cost, self.margin];
        if finite.iter().any(|v| !v.is_finite()) {
            return Err("a date, limit or cost is not a finite number".into());
        }
        if !(self.step > 0.0 && self.max_tof > 0.0 && self.launch_end >= self.launch_start) {
            return Err("the launch window, the longest leg and the step must be positive".into());
        }
        if self.max_tof <= 2.0 * self.step {
            return Err("the longest leg is under two steps".into());
        }
        if self.time_cost < 0.0 || self.margin < 0.0 {
            return Err("the time cost and the margin can't be negative".into());
        }
        let steps = (self.launch_end + self.max_tof - self.launch_start) / self.step;
        if steps >= MAX_GRID as f64 {
            return Err(format!("{steps:.0} grid dates, at most {MAX_GRID} are allowed: use a longer step or a shorter window"));
        }
        match sequence {
            None if self.from == self.to => Err("the departure and the target are the same body".into()),
            None if self.max_flybys > MAX_FLYBYS => Err(format!("at most {MAX_FLYBYS} flybys are allowed")),
            None => Ok(()),
            Some(s) => check_sequence(sys, self.from, s).and_then(|()| {
                if s.last() == Some(&self.to) { Ok(()) } else { Err("the sequence doesn't end at the target".into()) }
            }),
        }
    }
}

/// Whether a craft can leave `from` and fly by each body of `sequence` up to the last, its target.
pub fn check_sequence(sys: &System, from: usize, sequence: &[usize]) -> Result<(), String> {
    let n = sys.bodies.len();
    if sequence.is_empty() || sequence.len() > MAX_FLYBYS + 1 {
        return Err(format!("a sequence needs 1 to {} bodies after the departure", MAX_FLYBYS + 1));
    }
    if let Some(&k) = std::iter::once(&from).chain(sequence).find(|&&k| k >= n) {
        return Err(format!("body {k} is not one of the {n} bodies"));
    }
    if sequence.len() == 1 && sequence[0] == from {
        return Err("the departure and the target are the same body".into());
    }
    match sequence[..sequence.len() - 1].iter().find(|&&k| !sys.bodies[k].can_be_flown_past()) {
        Some(&k) => Err(format!("{} has too little gravity to fly past", sys.bodies[k].name)),
        None => Ok(()),
    }
}

/// One leg as flown: from a planet, coast, burn, arc to the next planet. Dates in days, km and
/// km/s, relative to the central body. A flyby-only leg has its (zero) burn at the start.
#[derive(Clone, Debug)]
pub struct Leg {
    pub depart: f64,
    pub arrive: f64,
    pub burn: f64,
    /// The planet left, and the craft's velocity after it.
    pub r1: V3,
    pub vp1: V3,
    pub v1: V3,
    /// The burn, before and after.
    pub r_burn: V3,
    pub v_before: V3,
    pub v_after: V3,
    /// The planet reached, and the craft's velocity before it.
    pub r2: V3,
    pub vp2: V3,
    pub v2: V3,
    /// The flyby this leg starts with; none for the first.
    pub flyby: Option<Flyby>,
}

impl Leg {
    pub fn vinf_out(&self) -> V3 {
        sub(self.v1, self.vp1)
    }

    pub fn vinf_in(&self) -> V3 {
        sub(self.v2, self.vp2)
    }

    pub fn burn_dv(&self) -> V3 {
        sub(self.v_after, self.v_before)
    }
}

/// A flyby at the start of a leg.
#[derive(Clone, Copy, Debug)]
pub struct Flyby {
    /// Burn wherever gravity alone can't do it, km/s.
    pub dv: f64,
    /// Periapsis, km from the centre, never below the lowest allowed.
    pub periapsis_km: f64,
    /// Turn of v∞ by gravity, radians.
    pub turn: f64,
}

impl Flyby {
    fn powered(vin: V3, vout: V3, p: &Planet) -> Self {
        let (n1, n2) = (norm(vin), norm(vout));
        let c = (vin[0] * vout[0] + vin[1] * vout[1] + vin[2] * vout[2]) / (n1 * n2);
        let turn = c.clamp(-1.0, 1.0).acos().min(max_turn(p, n1));
        let periapsis_km = p.mu / (n1 * n1) * (1.0 / (0.5 * turn).sin() - 1.0);
        Flyby { dv: flyby_dv(vin, vout, p), periapsis_km: periapsis_km.max(p.safe_radius * p.radius_km), turn }
    }
}

/// Search statistics, reported as it runs.
#[derive(Clone, Debug, Default)]
pub struct Progress {
    /// Sequence prefix being searched.
    pub current: Vec<usize>,
    pub nodes: usize,
    pub pruned: usize,
    pub sequences: usize,
    pub lambert: usize,
    /// Best score found so far, km/s.
    pub best: f64,
    /// Share of the tree of sequences searched. Branches differ in size, so only a rough guide.
    pub share: f64,
}

/// Follows a search from outside, and can stop it.
pub trait Monitor {
    /// A new branch is being searched.
    fn branch(&mut self, progress: &Progress);

    /// Called often, at least once per grid date. False stops the search.
    fn go_on(&mut self, _progress: &Progress) -> bool {
        true
    }
}

/// Reports branches to a closure.
struct Report<'a>(&'a mut dyn FnMut(&Progress));

impl Monitor for Report<'_> {
    fn branch(&mut self, progress: &Progress) {
        (self.0)(progress)
    }
}

/// Why a search ended without an answer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stopped {
    ByMonitor,
    /// The tables would have grown past the limit.
    OutOfMemory,
}

/// One Lambert arc on the grid: v∞ at each end, NaN if there is no solution. Single precision is
/// plenty for the grid; `Problem::route_cost` recomputes reported routes in double.
#[derive(Clone, Copy)]
struct Arc {
    vd: [f32; 3],
    va: [f32; 3],
}

const NO_ARC: Arc = Arc { vd: [f32::NAN; 3], va: [f32::NAN; 3] };

/// All arcs from one planet to another: by departure grid index, then by duration index.
/// Rows are computed on first use.
struct Table {
    /// Shortest leg, grid steps.
    lo: usize,
    /// Number of durations.
    m: usize,
    rows: Vec<Option<Vec<Arc>>>,
}

/// DP state after a leg from `a` to `b`: `v[g * m + i]` is the cheapest score so far for a leg
/// departing on grid date `g` with duration index `i`; `back` holds the previous leg's duration index.
struct Layer {
    a: usize,
    b: usize,
    lo: usize,
    m: usize,
    v: Vec<f32>,
    back: Vec<u16>,
}

/// An empty vector with room for `n`. Running out of memory ends the search, not the program.
fn reserve<T>(n: usize) -> Result<Vec<T>, Stopped> {
    let mut v = Vec::new();
    v.try_reserve_exact(n).map_err(|_| Stopped::OutOfMemory)?;
    Ok(v)
}

/// What a layer holds per cell, for counting memory.
type LayerCell = [u16; 3];

impl Layer {
    fn new((a, b): (usize, usize), t: &Table, n_grid: usize) -> Result<Self, Stopped> {
        let cells = n_grid * t.m;
        let (mut v, mut back) = (reserve(cells)?, reserve(cells)?);
        v.resize(cells, f32::INFINITY);
        back.resize(cells, 0);
        Ok(Layer { a, b, lo: t.lo, m: t.m, v, back })
    }

    fn min(&self) -> f32 {
        self.v.iter().copied().fold(f32::INFINITY, f32::min)
    }
}

struct Search<'a> {
    prob: &'a Problem,
    sys: &'a System,
    n_grid: usize,
    n_launch: usize,
    /// Planet states on every grid date: `eph[planet][g]`, km and km/s. Empty for planets not visited.
    eph: Vec<Vec<(V3, V3)>>,
    tables: HashMap<(usize, usize), Option<Table>>,
    candidates: Vec<usize>,
    /// Restricts the search to one sequence (after the departure planet).
    only: Option<Vec<usize>>,
    /// Keeps routes within this fraction of the best score.
    margin: f64,
    /// Routes to keep per sequence, each from a different launch window.
    windows: usize,
    stack: Vec<Layer>,
    best: f64,
    routes: Vec<Route>,
    progress: Progress,
    monitor: &'a mut dyn Monitor,
    /// Table bytes held, and allowed.
    memory: usize,
    memory_limit: usize,
}

fn to_f32(v: V3) -> [f32; 3] {
    [v[0] as f32, v[1] as f32, v[2] as f32]
}
fn to_f64(v: [f32; 3]) -> V3 {
    [v[0] as f64, v[1] as f64, v[2] as f64]
}

impl<'a> Search<'a> {
    fn new(
        sys: &'a System,
        prob: &'a Problem,
        only: Option<Vec<usize>>,
        margin: f64,
        memory_limit: usize,
        monitor: &'a mut dyn Monitor,
    ) -> Result<Self, Stopped> {
        let (n_launch, n_grid) = prob.grid();
        let candidates = prob.candidates(sys);
        // Only the bodies this search can visit, against the memory limit like everything else.
        let visited = |k: usize| match &only {
            Some(only) => k == prob.from || only.contains(&k),
            None => k == prob.from || k == prob.to || candidates.contains(&k),
        };
        let states = |k: usize| if visited(k) { n_grid } else { 0 };
        let memory = (0..sys.bodies.len()).map(states).sum::<usize>() * std::mem::size_of::<(V3, V3)>();
        if memory > memory_limit {
            return Err(Stopped::OutOfMemory);
        }
        let mut eph = Vec::with_capacity(sys.bodies.len());
        for (k, p) in sys.bodies.iter().enumerate() {
            let mut row = reserve(states(k))?;
            row.extend((0..states(k)).map(|g| p.state_at(prob.launch_start + g as f64 * prob.step)));
            eph.push(row);
        }
        Ok(Search {
            prob,
            sys,
            n_grid,
            n_launch,
            eph,
            tables: HashMap::new(),
            candidates,
            windows: if only.is_some() { FIXED_SEQUENCE_WINDOWS } else { 1 },
            only,
            margin,
            stack: Vec::new(),
            best: f64::INFINITY,
            routes: Vec::new(),
            progress: Progress { best: f64::INFINITY, ..Default::default() },
            monitor,
            memory,
            memory_limit,
        })
    }

    fn go_on(&mut self) -> Result<(), Stopped> {
        if self.monitor.go_on(&self.progress) { Ok(()) } else { Err(Stopped::ByMonitor) }
    }

    /// Counts `n` values of type `T` against the memory limit.
    fn claim<T>(&mut self, n: usize) -> Result<(), Stopped> {
        self.memory = self.memory.saturating_add(n.saturating_mul(std::mem::size_of::<T>()));
        if self.memory <= self.memory_limit { Ok(()) } else { Err(Stopped::OutOfMemory) }
    }

    fn new_layer(&mut self, key: (usize, usize)) -> Result<Layer, Stopped> {
        self.claim::<LayerCell>(self.n_grid * self.table(key).m)?;
        Layer::new(key, self.table(key), self.n_grid)
    }

    /// Scores at or above this can't lead to a route worth keeping.
    fn bound(&self) -> f32 {
        (self.best * (1.0 + self.margin)) as f32
    }

    /// Makes sure the table for `key` exists (if the leg is possible at all) and has row `g`.
    fn ensure_row(&mut self, key: (usize, usize), g: usize) -> Result<bool, Stopped> {
        self.go_on()?;
        let (prob, sys, n_grid) = (self.prob, self.sys, self.n_grid);
        let table = self.tables.entry(key).or_insert_with(|| {
            prob.leg_bounds(sys, key.0, key.1).map(|(lo, hi)| {
                let lo_i = (lo / prob.step).ceil() as usize;
                let hi_i = (hi / prob.step).floor() as usize;
                Table { lo: lo_i, m: hi_i + 1 - lo_i, rows: vec![None; n_grid] }
            })
        });
        let Some(m) = table.as_ref().map(|t| t.m) else { return Ok(false) };
        if self.table(key).rows[g].is_none() {
            self.claim::<Arc>(m)?;
            let table = self.tables.get_mut(&key).and_then(|t| t.as_mut()).unwrap();
            let (r1, vp1) = self.eph[key.0][g];
            let mut row = reserve(table.m)?;
            row.extend((0..table.m).map(|i| {
                let g2 = g + table.lo + i;
                if g2 >= n_grid {
                    return NO_ARC;
                }
                let (r2, vp2) = self.eph[key.1][g2];
                self.progress.lambert += 1;
                match sys.lambert(r1, r2, (table.lo + i) as f64 * prob.step * DAY_S) {
                    Some((v1, v2)) => Arc { vd: to_f32(sub(v1, vp1)), va: to_f32(sub(v2, vp2)) },
                    None => NO_ARC,
                }
            }));
            table.rows[g] = Some(row);
        }
        Ok(true)
    }

    fn table(&self, key: (usize, usize)) -> &Table {
        self.tables[&key].as_ref().unwrap()
    }

    /// The first leg, from the departure planet to `b`, launching in the window.
    fn first_layer(&mut self, b: usize) -> Result<Option<Layer>, Stopped> {
        let key = (self.prob.from, b);
        let bound = self.bound();
        let mut layer: Option<Layer> = None;
        for g in 0..self.n_launch {
            if !self.ensure_row(key, g)? {
                return Ok(None);
            }
            if layer.is_none() {
                layer = Some(self.new_layer(key)?);
            }
            let l = layer.as_mut().unwrap();
            let t = self.table(key);
            let row = t.rows[g].as_ref().unwrap();
            for (i, arc) in row.iter().enumerate() {
                if arc.vd[0].is_nan() {
                    continue;
                }
                let days = (t.lo + i) as f64 * self.prob.step;
                let v = self.sys.parking.burn(&self.sys.bodies[key.0], norm(to_f64(arc.vd))) + self.prob.time_cost * days;
                if (v as f32) < bound {
                    l.v[g * t.m + i] = v as f32;
                }
            }
        }
        Ok(layer)
    }

    /// Extends `prev` (ending at a flyby of `prev.b`) with a leg to `c`.
    fn extend(&mut self, prev: &Layer, c: usize) -> Result<Option<Layer>, Stopped> {
        let key_in = (prev.a, prev.b);
        let key_out = (prev.b, c);
        let flyby = &self.sys.bodies[prev.b];
        let bound = self.bound();
        let mut next: Option<Layer> = None;
        // Incoming arcs at one encounter date: (score, v∞, |v∞|, max turn, duration index).
        let mut incoming: Vec<(f64, V3, f64, f64, usize)> = Vec::new();

        for e in 0..self.n_grid {
            incoming.clear();
            let t_in = self.table(key_in);
            for i in 0..prev.m {
                if e < prev.lo + i {
                    break;
                }
                let g = e - prev.lo - i;
                let v = prev.v[g * prev.m + i];
                if v < bound {
                    let vin = to_f64(t_in.rows[g].as_ref().unwrap()[i].va);
                    let n1 = norm(vin);
                    incoming.push((v as f64, vin, n1, max_turn(flyby, n1), i));
                }
            }
            if incoming.is_empty() {
                continue;
            }
            if !self.ensure_row(key_out, e)? {
                return Ok(None);
            }
            if next.is_none() {
                next = Some(self.new_layer(key_out)?);
            }
            let l = next.as_mut().unwrap();
            let t_out = self.table(key_out);
            let row = t_out.rows[e].as_ref().unwrap();
            for (j, arc) in row.iter().enumerate() {
                if arc.vd[0].is_nan() {
                    continue;
                }
                let vout = to_f64(arc.vd);
                let n2 = norm(vout);
                let (mut best, mut arg) = (f64::INFINITY, 0);
                for &(v, vin, n1, amax, i) in &incoming {
                    // The burn is at least the change in speed.
                    if v + (n1 - n2).abs() >= best {
                        continue;
                    }
                    let total = v + flyby_dv_with(vin, n1, amax, vout, n2);
                    if total < best {
                        best = total;
                        arg = i;
                    }
                }
                let total = best + self.prob.time_cost * (t_out.lo + j) as f64 * self.prob.step;
                if (total as f32) < bound {
                    l.v[e * t_out.m + j] = total as f32;
                    l.back[e * t_out.m + j] = arg as u16;
                }
            }
        }
        Ok(next)
    }

    /// Records the best routes ending with the top layer, which arrives at the target: the best
    /// one, or with `windows` > 1 the best in each distinct launch window. With `Arrival::variety` also
    /// a few that cost about the same and arrive from elsewhere.
    fn arrive(&mut self) -> Result<(), Stopped> {
        let distinct = self.sys.distinct_launch_days(self.prob.from, self.prob.to);
        let top = self.stack.last().unwrap();
        let t = self.table((top.a, top.b));
        let target = &self.sys.bodies[top.b];
        let bound = self.bound() as f64;
        let mut finals: Vec<(f64, usize, usize)> = Vec::new();
        for g in 0..self.n_grid {
            for i in 0..top.m {
                let v = top.v[g * top.m + i];
                if !v.is_finite() {
                    continue;
                }
                let arc = t.rows[g].as_ref().unwrap()[i];
                let arrival = if self.prob.capture { self.sys.capture_dv(target, to_f64(arc.va)) } else { 0.0 };
                let total = v as f64 + arrival;
                if total < bound {
                    finals.push((total, g, i));
                }
            }
        }
        self.progress.sequences += 1;
        finals.sort_by(|a, b| a.0.total_cmp(&b.0));

        let bodies: Vec<usize> = std::iter::once(self.prob.from).chain(self.stack.iter().map(|l| l.b)).collect();
        let variety = self.sys.arrival.as_ref().map_or(0.0, |a| a.variety);
        let similar = finals.first().map_or(0.0, |f| f.0 * (1.0 + OTHER_ARRIVALS_MARGIN));
        let mut launches: Vec<f64> = Vec::new();
        let mut arrivals: Vec<V3> = Vec::new();
        let mut others = 0;
        for (n, (total, g, i)) in finals.into_iter().enumerate() {
            let elsewhere = variety > 0.0 && others < OTHER_ARRIVALS && total <= similar;
            if launches.len() == self.windows && !elsewhere {
                break;
            }
            if n % 4096 == 0 {
                self.go_on()?;
            }
            let va = to_f64(self.table((self.stack[self.stack.len() - 1].a, bodies[bodies.len() - 1])).rows[g].as_ref().unwrap()[i].va);
            let apart = |b: &V3| (dot(va, *b) / (norm(va) * norm(*b))).clamp(-1.0, 1.0).acos() >= variety;
            let elsewhere = elsewhere && arrivals.iter().all(apart);
            if launches.len() == self.windows && !elsewhere {
                continue;
            }
            let dates = self.backtrack(g, i);
            if launches.len() < self.windows && launches.iter().all(|&l| (l - dates[0]).abs() >= distinct) {
                launches.push(dates[0]);
            } else if elsewhere {
                others += 1;
            } else {
                continue;
            }
            arrivals.push(va);
            if let Some(cost) = self.prob.route_cost(self.sys, &bodies, &dates) {
                self.routes.push(Route { bodies: bodies.clone(), dates, cost, grid_score: total });
                self.best = self.best.min(total);
                self.progress.best = self.best;
            }
        }
        Ok(())
    }

    /// Encounter dates of the route whose last leg departs on grid date `g` with duration index `i`,
    /// found by walking back through the layers.
    fn backtrack(&self, mut g: usize, mut i: usize) -> Vec<f64> {
        let n = self.stack.len();
        let mut idx = vec![0; n + 1];
        idx[n] = g + self.stack[n - 1].lo + i;
        for k in (0..n).rev() {
            idx[k] = g;
            if k > 0 {
                let mp = self.stack[k].back[g * self.stack[k].m + i] as usize;
                g -= self.stack[k - 1].lo + mp;
                i = mp;
            }
        }
        idx.iter().map(|&j| self.prob.launch_start + j as f64 * self.prob.step).collect()
    }

    /// Next planets to try after the top layer: the target first, so a bound comes early.
    fn children(&self) -> Vec<usize> {
        let depth = self.stack.len();
        if let Some(only) = &self.only {
            return only.get(depth).copied().into_iter().collect();
        }
        if depth > self.prob.max_flybys {
            return vec![];
        }
        let mut c = vec![self.prob.to];
        if depth < self.prob.max_flybys {
            c.extend(&self.candidates);
        }
        c
    }

    /// Whether the top layer completes a route: at the end of a fixed sequence, else at the target.
    fn complete(&self) -> bool {
        match (&self.only, self.stack.last()) {
            (Some(only), _) => self.stack.len() == only.len(),
            (None, Some(top)) => top.b == self.prob.to,
            (None, None) => false,
        }
    }

    fn push_and_descend(&mut self, layer: Option<Layer>, share: (f64, f64)) -> Result<(), Stopped> {
        self.progress.nodes += 1;
        self.progress.share = share.0;
        let held = layer.as_ref().map_or(0, |l| l.v.len() * std::mem::size_of::<LayerCell>());
        match layer {
            Some(l) if l.min() < self.bound() => {
                self.stack.push(l);
                self.progress.current = std::iter::once(self.prob.from).chain(self.stack.iter().map(|l| l.b)).collect();
                self.monitor.branch(&self.progress);
                self.descend(share)?;
                self.stack.pop();
            }
            _ => self.progress.pruned += 1,
        }
        self.memory -= held;
        Ok(())
    }

    /// Searches everything after the top layer, which is the part `share` of the whole tree.
    fn descend(&mut self, share: (f64, f64)) -> Result<(), Stopped> {
        if self.complete() {
            return self.arrive();
        }
        let children = self.children();
        let part = (share.1 - share.0) / children.len().max(1) as f64;
        for (k, c) in children.into_iter().enumerate() {
            let layer = if self.stack.is_empty() {
                self.first_layer(c)?
            } else {
                let top = self.stack.pop().unwrap();
                let next = self.extend(&top, c);
                self.stack.push(top);
                next?
            };
            let start = share.0 + part * k as f64;
            self.push_and_descend(layer, (start, start + part))?;
        }
        Ok(())
    }
}

/// Best route for each flyby sequence within `prob.margin` of the overall best, cheapest first.
pub fn search(prob: &Problem, report: &mut dyn FnMut(&Progress)) -> Vec<Route> {
    search_reporting(prob, None, report)
}

/// Best route in each of up to `FIXED_SEQUENCE_WINDOWS` distinct launch windows for one fixed
/// sequence (planet indices after the departure planet, ending at the target), cheapest first.
/// `prob.margin` and `prob.max_flybys` are ignored.
pub fn search_sequence(prob: &Problem, sequence: &[usize]) -> Vec<Route> {
    search_reporting(prob, Some(sequence), &mut |_| {})
}

/// `search`, or `search_sequence` if `sequence` is given, in the solar system.
pub(crate) fn search_reporting(prob: &Problem, sequence: Option<&[usize]>, report: &mut dyn FnMut(&Progress)) -> Vec<Route> {
    search_in(&System::solar(), prob, sequence, usize::MAX, &mut Report(report)).unwrap_or_default()
}

/// `search`, or `search_sequence` if `sequence` is given, in any system. `monitor` can stop it, and
/// it stops itself rather than hold more than `memory_limit` bytes of tables. `prob` must pass
/// `Problem::check`.
pub fn search_in(
    sys: &System,
    prob: &Problem,
    sequence: Option<&[usize]>,
    memory_limit: usize,
    monitor: &mut dyn Monitor,
) -> Result<Vec<Route>, Stopped> {
    let margin = if sequence.is_some() { FIXED_SEQUENCE_MARGIN } else { prob.margin };
    let mut s = Search::new(sys, prob, sequence.map(<[usize]>::to_vec), margin, memory_limit, monitor)?;
    s.descend((0.0, 1.0))?;
    s.progress.share = 1.0;
    s.monitor.branch(&s.progress);
    let cutoff = s.best * (1.0 + margin);
    let mut routes: Vec<Route> = s.routes.into_iter().filter(|r| r.grid_score <= cutoff).collect();
    routes.sort_by(|a, b| a.grid_score.total_cmp(&b.grid_score));
    Ok(routes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bodies::planets;

    #[test]
    fn unpowered_flyby_within_turn_limit_is_free() {
        let earth = &planets()[2];
        let vin = [5.0, 0.0, 0.0];
        let a = 0.5 * max_turn(earth, 5.0);
        let vout = [5.0 * a.cos(), 5.0 * a.sin(), 0.0];
        assert!(flyby_dv(vin, vout, earth) < 1e-9);
        // Same direction, different speed: the burn is the speed change.
        assert!((flyby_dv(vin, [7.0, 0.0, 0.0], earth) - 2.0).abs() < 1e-9);
    }

    fn mjd(y: i32, m: u32, d: u32) -> f64 {
        // Days from 2000-01-01 12:00 to y-m-d 00:00 (proleptic Gregorian).
        let days_from_civil = |y: i32, m: u32, d: u32| {
            let y = if m <= 2 { y - 1 } else { y };
            let era = y.div_euclid(400);
            let yoe = (y - era * 400) as i64;
            let mp = (m as i64 + 9) % 12;
            let doy = (153 * mp + 2) / 5 + d as i64 - 1;
            let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
            era as i64 * 146_097 + doe - 719_468
        };
        (days_from_civil(y, m, d) - days_from_civil(2000, 1, 1)) as f64 - 0.5
    }

    #[test]
    fn finds_cassinis_window() {
        // EVVEJS from an 18-month window around Cassini's launch (1997-10-15), as in the prototype.
        let prob = Problem {
            from: 2,
            to: 5,
            launch_start: mjd(1997, 1, 1),
            launch_end: mjd(1998, 7, 1),
            max_flybys: 4,
            capture: true,
            time_cost: 0.0,
            max_tof: 3650.0,
            step: 5.0,
            margin: 0.0,
        };
        let r = &search_sequence(&prob, &[1, 1, 2, 4, 5])[0];
        assert!(r.dates[0] > mjd(1997, 9, 1) && r.dates[0] < mjd(1997, 12, 31), "launch {}", r.dates[0]);
        assert!(r.dates[1] > mjd(1998, 3, 1) && r.dates[1] < mjd(1998, 7, 1), "first Venus {}", r.dates[1]);
        assert!(r.dates[3] > mjd(1999, 7, 1) && r.dates[3] < mjd(1999, 10, 1), "Earth {}", r.dates[3]);
        // Grid and continuous scoring agree.
        assert!((r.grid_score - r.cost.score()).abs() < 1e-3, "{} vs {}", r.grid_score, r.cost.score());
    }

    #[test]
    fn fixed_sequence_reports_each_launch_window() {
        // Direct Earth–Mars over five years: windows about 26 months apart.
        let prob = Problem {
            from: 2,
            to: 3,
            launch_start: mjd(2026, 1, 1),
            launch_end: mjd(2031, 1, 1),
            max_flybys: 0,
            capture: true,
            time_cost: 0.0,
            max_tof: 500.0,
            step: 5.0,
            margin: 0.0,
        };
        let routes = search_sequence(&prob, &[3]);
        assert!(routes.len() >= 2, "{} windows", routes.len());
        for (k, a) in routes.iter().enumerate() {
            for b in &routes[k + 1..] {
                assert!((a.dates[0] - b.dates[0]).abs() >= DISTINCT_LAUNCH_DAYS);
            }
        }
        assert!(routes.windows(2).all(|w| w[0].grid_score <= w[1].grid_score));
    }

    #[test]
    fn search_beats_or_matches_direct() {
        // Earth to Jupiter: flybys may help, but never make the best route worse than the direct one.
        let prob = Problem {
            from: 2,
            to: 4,
            launch_start: mjd(2030, 1, 1),
            launch_end: mjd(2032, 1, 1),
            max_flybys: 2,
            capture: true,
            time_cost: 0.0,
            max_tof: 2500.0,
            step: 10.0,
            margin: 0.1,
        };
        let direct = &search_sequence(&prob, &[4])[0];
        let routes = search(&prob, &mut |_| {});
        assert!(!routes.is_empty());
        assert!(routes[0].grid_score <= direct.grid_score + 1e-6);
        assert!(routes.iter().all(|r| r.grid_score <= routes[0].grid_score * 1.1 + 1e-6));
    }
}
