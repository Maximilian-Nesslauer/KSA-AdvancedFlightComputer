//! C interface to the trajectory engine. `../include/yarnball.h` documents it; the structs here
//! must match it field for field.
//!
//! Handles are keys into one table of reference-counted objects, so a stale or wrong handle is an
//! error and not a wild pointer, and an object freed during a call lives until that call returns.

#![allow(clippy::missing_safety_doc)]

use std::cell::RefCell;
use std::collections::HashMap;
use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, TryLockError};

use engine::bodies::{elements_from_state, OrbitElements, Physical, Planet};
use engine::mga::{check_sequence, search_in, Leg, Monitor, Problem, Progress, Stopped, DEFAULT_MEMORY, MAX_FLYBYS};
use engine::mga1dsm::Refiner;
use engine::porkchop::{fill, Grid};
use engine::system::{Arrival, Orbit, Periapsis, System};
use engine::DAY_S;

pub const ABI_VERSION: u32 = 2;
/// Most steps of either axis of the arrival prices.
pub const MAX_ARRIVAL_STEPS: usize = 1024;
pub const MAX_ROUTE: usize = MAX_FLYBYS + 2;
pub const MAX_BODIES: usize = 256;
pub const MAX_CELLS: usize = 4_000_000;

pub const OK: i32 = 0;
pub const CANCELLED: i32 = 1;
pub const NULL_POINTER: i32 = -1;
pub const BAD_ARGUMENT: i32 = -2;
pub const BAD_HANDLE: i32 = -3;
pub const BUFFER_TOO_SMALL: i32 = -4;
pub const OUT_OF_MEMORY: i32 = -5;
pub const NO_SOLUTION: i32 = -6;
pub const BUSY: i32 = -7;
pub const INTERNAL: i32 = -8;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Elements {
    pub semi_major_axis: f64,
    pub eccentricity: f64,
    pub inclination: f64,
    pub raan: f64,
    pub arg_periapsis: f64,
    pub mean_anomaly: f64,
    pub mean_motion: f64,
    pub raan_rate: f64,
    pub arg_periapsis_rate: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Body {
    pub orbit: Elements,
    pub mu: f64,
    pub radius: f64,
    pub safe_radius: f64,
    pub soi: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ProblemDesc {
    pub from: u32,
    pub to: u32,
    pub max_flybys: u32,
    pub capture: u32,
    pub launch_start: f64,
    pub launch_end: f64,
    pub max_tof: f64,
    pub step: f64,
    pub time_cost: f64,
    pub margin: f64,
    pub parking_radius: f64,
    pub parking_e: f64,
    pub capture_radius: f64,
    pub capture_e: f64,
    pub max_memory: u64,
    pub arrival_dv: *const f64,
    pub arrival_speeds: u32,
    pub arrival_tilts: u32,
    pub arrival_top_speed: f64,
    pub arrival_pole: Vec3,
    pub arrival_variety: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct GridDesc {
    pub from: u32,
    pub to: u32,
    pub n_dep: u32,
    pub n_tof: u32,
    pub dep_start: f64,
    pub dep_end: f64,
    pub tof_min: f64,
    pub tof_max: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct RouteDesc {
    pub bodies: u32,
    pub reserved: u32,
    pub departure_dv: f64,
    pub flyby_dv: f64,
    pub burn_dv: f64,
    pub arrival_dv: f64,
    pub total_dv: f64,
    pub score: f64,
    pub vinf_launch: f64,
    pub vinf_arrive: f64,
    pub depart: f64,
    pub arrive: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LegDesc {
    pub body_from: u32,
    pub body_to: u32,
    pub depart: f64,
    pub burn: f64,
    pub arrive: f64,
    pub body1_position: Vec3,
    pub body1_velocity: Vec3,
    pub velocity1: Vec3,
    pub burn_position: Vec3,
    pub velocity_before: Vec3,
    pub velocity_after: Vec3,
    pub body2_position: Vec3,
    pub body2_velocity: Vec3,
    pub velocity2: Vec3,
    pub flyby_dv: f64,
    pub flyby_radius: f64,
    pub flyby_turn: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ProgressDesc {
    pub share: f64,
    pub best_score: f64,
    pub branches: u64,
    pub pruned: u64,
    pub sequences: u64,
    pub arcs: u64,
    pub route_length: u32,
    pub route: [u32; MAX_ROUTE],
    pub reserved: u32,
}

impl Default for ProgressDesc {
    fn default() -> Self {
        ProgressDesc {
            share: 0.0,
            best_score: f64::INFINITY,
            branches: 0,
            pruned: 0,
            sequences: 0,
            arcs: 0,
            route_length: 0,
            route: [0; MAX_ROUTE],
            reserved: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Refinement {
    pub generations: u64,
    pub evaluations: u64,
    pub rounds: u64,
    pub seed_score: f64,
    pub best_score: f64,
}

// ---- Errors ---------------------------------------------------------------------------------

struct Fail(i32, String);
type Res<T> = Result<T, Fail>;

fn fail<T>(status: i32, message: impl Into<String>) -> Res<T> {
    Err(Fail(status, message.into()))
}

thread_local! {
    static LAST_ERROR: RefCell<String> = const { RefCell::new(String::new()) };
}

fn set_error(message: String) {
    // The thread may be ending; then there is nobody left to read it.
    let _ = LAST_ERROR.try_with(|e| *e.borrow_mut() = message);
}

/// Runs the body of an exported function. Failures and panics become a status and a message.
fn guard(body: impl FnOnce() -> Res<()>) -> i32 {
    match catch_unwind(AssertUnwindSafe(body)) {
        Ok(Ok(())) => OK,
        Ok(Err(Fail(status, message))) => {
            set_error(message);
            status
        }
        Err(payload) => {
            let what = payload
                .downcast_ref::<String>()
                .map(String::as_str)
                .or_else(|| payload.downcast_ref::<&str>().copied())
                .unwrap_or("unknown fault");
            set_error(format!("engine fault: {what}"));
            // Dropping a payload could itself panic, outside this catch.
            std::mem::forget(payload);
            INTERNAL
        }
    }
}

// ---- Handles --------------------------------------------------------------------------------

struct MonitorState {
    cancelled: AtomicBool,
    arcs: AtomicU64,
    latest: Mutex<ProgressDesc>,
}

struct RouteList(Vec<(RouteDesc, Vec<LegDesc>)>);

struct RefinerState {
    refiner: Refiner,
    bodies: Vec<u32>,
    seed_score: f64,
}

#[derive(Clone)]
enum Object {
    System(Arc<System>),
    Monitor(Arc<MonitorState>),
    Routes(Arc<RouteList>),
    Refiner(Arc<Mutex<RefinerState>>),
}

static OBJECTS: Mutex<Option<HashMap<u64, Object>>> = Mutex::new(None);
/// Never reused, so a freed handle can't come to mean something else.
static NEXT: AtomicU64 = AtomicU64::new(1);

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn store(object: Object) -> u64 {
    let id = NEXT.fetch_add(1, Ordering::Relaxed);
    lock(&OBJECTS).get_or_insert_with(HashMap::new).insert(id, object);
    id
}

fn find(handle: u64) -> Option<Object> {
    lock(&OBJECTS).as_ref()?.get(&handle).cloned()
}

fn system(handle: u64) -> Res<Arc<System>> {
    match find(handle) {
        Some(Object::System(s)) => Ok(s),
        _ => fail(BAD_HANDLE, "not a system handle"),
    }
}

fn routes(handle: u64) -> Res<Arc<RouteList>> {
    match find(handle) {
        Some(Object::Routes(r)) => Ok(r),
        _ => fail(BAD_HANDLE, "not a route list handle"),
    }
}

fn refiner(handle: u64) -> Res<Arc<Mutex<RefinerState>>> {
    match find(handle) {
        Some(Object::Refiner(r)) => Ok(r),
        _ => fail(BAD_HANDLE, "not a refiner handle"),
    }
}

fn monitor(handle: u64) -> Res<Arc<MonitorState>> {
    match find(handle) {
        Some(Object::Monitor(m)) => Ok(m),
        _ => fail(BAD_HANDLE, "not a monitor handle"),
    }
}

/// The monitor of a call, which may be none.
struct Watch(Option<Arc<MonitorState>>);

impl Watch {
    fn new(handle: u64) -> Res<Self> {
        Ok(Watch(if handle == 0 { None } else { Some(monitor(handle)?) }))
    }

    fn cancelled(&self) -> bool {
        self.0.as_ref().is_some_and(|m| m.cancelled.load(Ordering::Relaxed))
    }

    fn write(&self, change: impl FnOnce(&mut ProgressDesc)) {
        if let Some(m) = &self.0 {
            change(&mut lock(&m.latest));
        }
    }
}

impl Monitor for Watch {
    fn branch(&mut self, p: &Progress) {
        self.write(|out| {
            out.share = p.share;
            out.best_score = p.best * 1000.0;
            out.branches = p.nodes as u64;
            out.pruned = p.pruned as u64;
            out.sequences = p.sequences as u64;
            out.route_length = p.current.len().min(MAX_ROUTE) as u32;
            for (slot, &b) in out.route.iter_mut().zip(&p.current) {
                *slot = b as u32;
            }
        });
    }

    fn go_on(&mut self, p: &Progress) -> bool {
        if let Some(m) = &self.0 {
            m.arcs.store(p.lambert as u64, Ordering::Relaxed);
        }
        !self.cancelled()
    }
}

// ---- Arguments ------------------------------------------------------------------------------

unsafe fn read<'a, T>(p: *const T, name: &str) -> Res<&'a T> {
    if p.is_null() { fail(NULL_POINTER, format!("{name} is null")) } else { Ok(&*p) }
}

unsafe fn slice<'a, T>(p: *const T, n: usize, max: usize, name: &str) -> Res<&'a [T]> {
    if n > max {
        return fail(BAD_ARGUMENT, format!("{n} {name}, at most {max} are allowed"));
    }
    if n == 0 {
        return Ok(&[]);
    }
    if p.is_null() { fail(NULL_POINTER, format!("{name} is null")) } else { Ok(std::slice::from_raw_parts(p, n)) }
}

fn check_out<T>(p: *mut T, name: &str) -> Res<()> {
    if p.is_null() { fail(NULL_POINTER, format!("{name} is null")) } else { Ok(()) }
}

fn need(ok: bool, message: impl FnOnce() -> String) -> Res<()> {
    if ok { Ok(()) } else { Err(Fail(BAD_ARGUMENT, message())) }
}

fn finite(values: &[f64], name: impl FnOnce() -> String) -> Res<()> {
    need(values.iter().all(|v| v.is_finite()), || format!("{} has a value that is not a finite number", name()))
}

fn km(v: &Vec3) -> [f64; 3] {
    [v.x / 1000.0, v.y / 1000.0, v.z / 1000.0]
}

fn metres(v: [f64; 3]) -> Vec3 {
    Vec3 { x: v[0] * 1000.0, y: v[1] * 1000.0, z: v[2] * 1000.0 }
}

fn indexes(v: &[u32]) -> Vec<usize> {
    v.iter().map(|&k| k as usize).collect()
}

fn planet(k: usize, mu_central: f64, b: &Body) -> Res<Planet> {
    let o = &b.orbit;
    let name = || format!("body {k}");
    finite(
        &[
            o.semi_major_axis, o.eccentricity, o.inclination, o.raan, o.arg_periapsis, o.mean_anomaly, o.mean_motion,
            o.raan_rate, o.arg_periapsis_rate, b.mu, b.radius, b.safe_radius, b.soi,
        ],
        name,
    )?;
    need(o.semi_major_axis > 0.0 && (0.0..1.0).contains(&o.eccentricity), || format!("{} is not on an elliptical orbit", name()))?;
    need(o.mean_motion >= 0.0, || format!("{} has a negative mean motion", name()))?;
    need(b.mu >= 0.0 && b.mu < mu_central, || format!("{} must have a gravitational parameter below the central body's", name()))?;
    need(b.radius >= 0.0 && b.soi >= 0.0, || format!("{} has a negative size", name()))?;
    need(b.mu == 0.0 || (b.radius > 0.0 && b.safe_radius >= b.radius), || {
        format!("{} needs a radius, and a lowest flyby radius no smaller", name())
    })?;
    let per_day = |rate: f64| rate.to_degrees() * DAY_S;
    let orbit = OrbitElements {
        a_km: o.semi_major_axis / 1000.0,
        e: o.eccentricity,
        i_deg: o.inclination.to_degrees(),
        raan_deg: o.raan.to_degrees(),
        argp_deg: o.arg_periapsis.to_degrees(),
        mean_anomaly_deg: o.mean_anomaly.to_degrees(),
        mean_motion_deg_day: (o.mean_motion > 0.0).then(|| per_day(o.mean_motion)),
        raan_rate_deg_day: per_day(o.raan_rate),
        argp_rate_deg_day: per_day(o.arg_periapsis_rate),
    };
    let physical = Physical {
        mu: b.mu * 1e-9,
        radius_km: b.radius / 1000.0,
        safe_radius_km: b.safe_radius / 1000.0,
        soi_km: (b.soi > 0.0).then_some(b.soi / 1000.0),
    };
    Ok(Planet::orbiting(&name(), mu_central * 1e-9, orbit, physical))
}

/// The orbit left or entered at `body`. `default` is the system's own, used for radius 0.
fn end_orbit(sys: &System, body: usize, radius: f64, e: f64, default: Orbit, name: &str) -> Res<Orbit> {
    finite(&[radius, e], || format!("the {name} orbit"))?;
    need(radius >= 0.0 && (0.0..1.0).contains(&e), || format!("the {name} orbit is not elliptical"))?;
    if radius == 0.0 {
        return Ok(if e > 0.0 { Orbit { e, ..default } } else { default });
    }
    need(sys.bodies[body].mu == 0.0 || radius / 1000.0 >= sys.bodies[body].radius_km, || format!("the {name} orbit goes underground"))?;
    Ok(Orbit { periapsis: Periapsis::Radius(radius / 1000.0), e })
}

/// The caller's table of arrival prices, copied. None without one.
unsafe fn arrival(p: &ProblemDesc) -> Res<Option<Arc<Arrival>>> {
    if p.arrival_dv.is_null() {
        return Ok(None);
    }
    need(p.capture != 0, || "arrival prices without a capture".into())?;
    let (speeds, tilts) = (p.arrival_speeds as usize, p.arrival_tilts as usize);
    let sizes = 1..=MAX_ARRIVAL_STEPS;
    need(sizes.contains(&speeds) && sizes.contains(&tilts), || {
        format!("{speeds} by {tilts} steps of arrival prices, 1 to {MAX_ARRIVAL_STEPS} are allowed")
    })?;
    let values = std::slice::from_raw_parts(p.arrival_dv, (speeds + 1) * (tilts + 1));
    need(values.iter().all(|v| v.is_finite() && *v >= 0.0), || "an arrival price is negative or not a finite number".into())?;
    let n = &p.arrival_pole;
    let length = (n.x * n.x + n.y * n.y + n.z * n.z).sqrt();
    need(length.is_finite() && length > 0.0, || "the arrival pole has no direction".into())?;
    need(p.arrival_top_speed.is_finite() && p.arrival_top_speed > 0.0, || "the arrival prices need a top speed".into())?;
    need((0.0..=std::f64::consts::PI).contains(&p.arrival_variety), || "the arrival variety is not an angle up to pi".into())?;
    Ok(Some(Arc::new(Arrival {
        pole: [n.x / length, n.y / length, n.z / length],
        top_kms: p.arrival_top_speed / 1000.0,
        speeds,
        tilts,
        price: values.iter().map(|v| v / 1000.0).collect(),
        variety: p.arrival_variety,
    })))
}

/// The engine's problem, and the system with the problem's orbits at both ends.
unsafe fn problem(sys: &System, p: &ProblemDesc, sequence: Option<&[usize]>) -> Res<(System, Problem)> {
    let prob = Problem {
        from: p.from as usize,
        to: p.to as usize,
        launch_start: p.launch_start / DAY_S,
        launch_end: p.launch_end / DAY_S,
        max_flybys: p.max_flybys as usize,
        capture: p.capture != 0,
        time_cost: p.time_cost * DAY_S / 1000.0,
        max_tof: p.max_tof / DAY_S,
        step: p.step / DAY_S,
        margin: p.margin,
    };
    prob.check(sys, sequence).map_err(|e| Fail(BAD_ARGUMENT, e))?;
    let mut sys = sys.clone();
    sys.parking = end_orbit(&sys, prob.from, p.parking_radius, p.parking_e, sys.parking, "parking")?;
    sys.capture = end_orbit(&sys, prob.to, p.capture_radius, p.capture_e, sys.capture, "capture")?;
    sys.arrival = arrival(p)?;
    Ok((sys, prob))
}

/// A route given by the caller: its bodies after the departure must be the problem's.
unsafe fn given_route(sys: &System, p: &ProblemDesc, bodies: &[u32], dates: &[f64]) -> Res<(System, Problem, Vec<usize>, Vec<f64>)> {
    need(bodies.len() >= 2, || "a route needs two bodies or more".into())?;
    let bodies = indexes(bodies);
    finite(dates, || "the dates".into())?;
    need(dates.windows(2).all(|w| w[1] > w[0]), || "the dates don't increase".into())?;
    check_sequence(sys, bodies[0], &bodies[1..]).map_err(|e| Fail(BAD_ARGUMENT, e))?;
    need(bodies[0] == p.from as usize, || "the route doesn't start at the problem's departure".into())?;
    let (sys, prob) = problem(sys, p, Some(&bodies[1..]))?;
    let dates = dates.iter().map(|t| t / DAY_S).collect();
    Ok((sys, prob, bodies, dates))
}

// ---- Results --------------------------------------------------------------------------------

struct Costs {
    departure: f64,
    flybys: f64,
    burns: f64,
    arrival: f64,
    time: f64,
    vinf_launch: f64,
    vinf_arrive: f64,
}

fn describe(bodies: &[u32], c: &Costs, legs: &[Leg]) -> (RouteDesc, Vec<LegDesc>) {
    let total = c.departure + c.flybys + c.burns + c.arrival;
    let route = RouteDesc {
        bodies: bodies.len() as u32,
        reserved: 0,
        departure_dv: c.departure * 1000.0,
        flyby_dv: c.flybys * 1000.0,
        burn_dv: c.burns * 1000.0,
        arrival_dv: c.arrival * 1000.0,
        total_dv: total * 1000.0,
        score: (total + c.time) * 1000.0,
        vinf_launch: c.vinf_launch * 1000.0,
        vinf_arrive: c.vinf_arrive * 1000.0,
        depart: legs[0].depart * DAY_S,
        arrive: legs[legs.len() - 1].arrive * DAY_S,
    };
    let legs = legs
        .iter()
        .enumerate()
        .map(|(k, l)| LegDesc {
            body_from: bodies[k],
            body_to: bodies[k + 1],
            depart: l.depart * DAY_S,
            burn: l.burn * DAY_S,
            arrive: l.arrive * DAY_S,
            body1_position: metres(l.r1),
            body1_velocity: metres(l.vp1),
            velocity1: metres(l.v1),
            burn_position: metres(l.r_burn),
            velocity_before: metres(l.v_before),
            velocity_after: metres(l.v_after),
            body2_position: metres(l.r2),
            body2_velocity: metres(l.vp2),
            velocity2: metres(l.v2),
            flyby_dv: l.flyby.map_or(0.0, |f| f.dv * 1000.0),
            flyby_radius: l.flyby.map_or(0.0, |f| f.periapsis_km * 1000.0),
            flyby_turn: l.flyby.map_or(0.0, |f| f.turn),
        })
        .collect();
    (route, legs)
}

fn grid_route(sys: &System, prob: &Problem, bodies: &[usize], dates: &[f64]) -> Res<(RouteDesc, Vec<LegDesc>)> {
    let Some((c, legs)) = prob.route(sys, bodies, dates) else {
        return fail(NO_SOLUTION, "no transfer joins the bodies on those dates");
    };
    let costs = Costs {
        departure: c.departure,
        flybys: c.flybys.iter().sum(),
        burns: 0.0,
        arrival: c.arrival,
        time: c.time,
        vinf_launch: c.vinf_launch,
        vinf_arrive: c.vinf_arrive,
    };
    let names: Vec<u32> = bodies.iter().map(|&b| b as u32).collect();
    Ok(describe(&names, &costs, &legs))
}

unsafe fn write_route(found: &(RouteDesc, Vec<LegDesc>), route: *mut RouteDesc, legs: *mut LegDesc, capacity: usize) -> Res<()> {
    check_out(route, "route")?;
    if !legs.is_null() {
        if capacity < found.1.len() {
            return fail(BUFFER_TOO_SMALL, format!("{} legs don't fit in {capacity}", found.1.len()));
        }
        std::ptr::copy_nonoverlapping(found.1.as_ptr(), legs, found.1.len());
    }
    *route = found.0;
    Ok(())
}

// ---- Exports --------------------------------------------------------------------------------

#[no_mangle]
pub extern "C" fn yb_abi_version() -> u32 {
    ABI_VERSION
}

#[no_mangle]
pub unsafe extern "C" fn yb_last_error(buffer: *mut c_char, capacity: usize) -> usize {
    catch_unwind(AssertUnwindSafe(|| {
        let message = LAST_ERROR.try_with(|e| e.borrow().clone()).unwrap_or_default();
        if !buffer.is_null() && capacity > 0 {
            let mut n = message.len().min(capacity - 1);
            while !message.is_char_boundary(n) {
                n -= 1;
            }
            std::ptr::copy_nonoverlapping(message.as_ptr(), buffer.cast::<u8>(), n);
            *buffer.add(n) = 0;
        }
        message.len() + 1
    }))
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn yb_live_handles() -> usize {
    catch_unwind(|| lock(&OBJECTS).as_ref().map_or(0, HashMap::len)).unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn yb_free(handle: u64) -> i32 {
    guard(|| {
        // Taken out under the lock, dropped after it.
        let object = lock(&OBJECTS).as_mut().and_then(|o| o.remove(&handle));
        if object.is_some() { Ok(()) } else { fail(BAD_HANDLE, "not a live handle") }
    })
}

#[no_mangle]
pub unsafe extern "C" fn yb_elements_from_state(mu: f64, position: *const Vec3, velocity: *const Vec3, out: *mut Elements) -> i32 {
    guard(|| {
        let (r, v) = (read(position, "position")?, read(velocity, "velocity")?);
        check_out(out, "out")?;
        finite(&[mu, r.x, r.y, r.z, v.x, v.y, v.z], || "the state".into())?;
        need(mu > 0.0, || "the gravitational parameter must be positive".into())?;
        let Some(o) = elements_from_state(km(r), km(v), mu * 1e-9) else {
            return fail(NO_SOLUTION, "the orbit is not elliptical");
        };
        *out = Elements {
            semi_major_axis: o.a_km * 1000.0,
            eccentricity: o.e,
            inclination: o.i_deg.to_radians(),
            raan: o.raan_deg.to_radians(),
            arg_periapsis: o.argp_deg.to_radians(),
            mean_anomaly: o.mean_anomaly_deg.to_radians(),
            mean_motion: 0.0,
            raan_rate: 0.0,
            arg_periapsis_rate: 0.0,
        };
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn yb_system_create(mu: f64, pole: *const Vec3, bodies: *const Body, count: usize, out: *mut u64) -> i32 {
    guard(|| {
        check_out(out, "out")?;
        need(mu.is_finite() && mu > 0.0, || "the central body needs a positive gravitational parameter".into())?;
        let bodies = slice(bodies, count, MAX_BODIES, "bodies")?;
        need(!bodies.is_empty(), || "a system needs a body".into())?;
        let bodies = bodies.iter().enumerate().map(|(k, b)| planet(k, mu, b)).collect::<Res<Vec<_>>>()?;
        let mut sys = System::new(mu * 1e-9, bodies);
        if !pole.is_null() {
            let p = &*pole;
            let n = (p.x * p.x + p.y * p.y + p.z * p.z).sqrt();
            need(n.is_finite() && n > 0.0, || "the pole has no direction".into())?;
            sys.pole = [p.x / n, p.y / n, p.z / n];
        }
        *out = store(Object::System(Arc::new(sys)));
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn yb_system_solar(out: *mut u64) -> i32 {
    guard(|| {
        check_out(out, "out")?;
        *out = store(Object::System(Arc::new(System::solar())));
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn yb_system_state(handle: u64, body: u32, time: f64, position: *mut Vec3, velocity: *mut Vec3) -> i32 {
    guard(|| {
        check_out(position, "position")?;
        check_out(velocity, "velocity")?;
        let sys = system(handle)?;
        finite(&[time], || "the time".into())?;
        let Some(p) = sys.bodies.get(body as usize) else {
            return fail(BAD_ARGUMENT, format!("body {body} is not one of the {} bodies", sys.bodies.len()));
        };
        let (r, v) = p.state_at(time / DAY_S);
        *position = metres(r);
        *velocity = metres(v);
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn yb_monitor_create(out: *mut u64) -> i32 {
    guard(|| {
        check_out(out, "out")?;
        *out = store(Object::Monitor(Arc::new(MonitorState {
            cancelled: AtomicBool::new(false),
            arcs: AtomicU64::new(0),
            latest: Mutex::new(ProgressDesc::default()),
        })));
        Ok(())
    })
}

#[no_mangle]
pub extern "C" fn yb_monitor_cancel(handle: u64) -> i32 {
    guard(|| {
        monitor(handle)?.cancelled.store(true, Ordering::Relaxed);
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn yb_monitor_read(handle: u64, out: *mut ProgressDesc) -> i32 {
    guard(|| {
        check_out(out, "out")?;
        let m = monitor(handle)?;
        let mut latest = *lock(&m.latest);
        latest.arcs = m.arcs.load(Ordering::Relaxed);
        *out = latest;
        Ok(())
    })
}

fn stopped_early<T>() -> Res<T> {
    fail(CANCELLED, "cancelled")
}

#[no_mangle]
pub unsafe extern "C" fn yb_porkchop(
    handle: u64,
    grid: *const GridDesc,
    monitor: u64,
    vinf_dep: *mut f64,
    vinf_arr: *mut f64,
    length: usize,
) -> i32 {
    guard(|| {
        let g = read(grid, "grid")?;
        check_out(vinf_dep, "vinf_dep")?;
        check_out(vinf_arr, "vinf_arr")?;
        let sys = system(handle)?;
        let watch = Watch::new(monitor)?;
        let n = sys.bodies.len();
        need((g.from as usize) < n && (g.to as usize) < n && g.from != g.to, || format!("bodies {} and {} are not two of the {n} bodies", g.from, g.to))?;
        finite(&[g.dep_start, g.dep_end, g.tof_min, g.tof_max], || "the grid".into())?;
        need(g.dep_end >= g.dep_start && g.tof_min > 0.0 && g.tof_max >= g.tof_min, || "the grid's ranges are not ordered".into())?;
        let cells = (g.n_dep as usize).saturating_mul(g.n_tof as usize);
        need((1..=MAX_CELLS).contains(&cells), || format!("{cells} cells, at least 1 and at most {MAX_CELLS} are allowed"))?;
        if length < cells {
            return fail(BUFFER_TOO_SMALL, format!("{cells} cells don't fit in {length}"));
        }
        let spec = Grid {
            dep: (g.dep_start / DAY_S, g.dep_end / DAY_S),
            n_dep: g.n_dep as usize,
            tof: (g.tof_min / DAY_S, g.tof_max / DAY_S),
            n_tof: g.n_tof as usize,
        };
        let (mut vd, mut va) = (vec![0.0; cells], vec![0.0; cells]);
        let done = fill(&sys, g.from as usize, g.to as usize, &spec, &mut vd, &mut va, &mut |share| {
            watch.write(|p| p.share = share);
            !watch.cancelled()
        });
        if !done {
            return stopped_early();
        }
        watch.write(|p| p.share = 1.0);
        for k in 0..cells {
            *vinf_dep.add(k) = vd[k] * 1000.0;
            *vinf_arr.add(k) = va[k] * 1000.0;
        }
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn yb_search(
    handle: u64,
    desc: *const ProblemDesc,
    sequence: *const u32,
    count: usize,
    monitor: u64,
    out: *mut u64,
) -> i32 {
    guard(|| {
        let desc = read(desc, "problem")?;
        check_out(out, "out")?;
        let sequence = indexes(slice(sequence, count, MAX_ROUTE - 1, "sequence bodies")?);
        let sequence = (!sequence.is_empty()).then_some(sequence.as_slice());
        let sys = system(handle)?;
        let mut watch = Watch::new(monitor)?;
        let (sys, prob) = problem(&sys, desc, sequence)?;
        let limit = if desc.max_memory == 0 { DEFAULT_MEMORY } else { usize::try_from(desc.max_memory).unwrap_or(usize::MAX) };
        let found = match search_in(&sys, &prob, sequence, limit, &mut watch) {
            Ok(found) => found,
            Err(Stopped::ByMonitor) => return stopped_early(),
            Err(Stopped::OutOfMemory) => {
                return fail(OUT_OF_MEMORY, format!("the search needs more than {} MB: use a longer step or a shorter window", limit >> 20))
            }
        };
        let list = found.iter().map(|r| grid_route(&sys, &prob, &r.bodies, &r.dates)).collect::<Res<Vec<_>>>()?;
        *out = store(Object::Routes(Arc::new(RouteList(list))));
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn yb_routes_count(handle: u64, out: *mut u32) -> i32 {
    guard(|| {
        check_out(out, "out")?;
        *out = routes(handle)?.0.len() as u32;
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn yb_routes_get(handle: u64, index: u32, route: *mut RouteDesc, legs: *mut LegDesc, capacity: usize) -> i32 {
    guard(|| {
        let list = routes(handle)?;
        let Some(found) = list.0.get(index as usize) else {
            return fail(BAD_ARGUMENT, format!("route {index} is not one of the {} routes", list.0.len()));
        };
        write_route(found, route, legs, capacity)
    })
}

#[no_mangle]
pub unsafe extern "C" fn yb_route_compute(
    handle: u64,
    desc: *const ProblemDesc,
    bodies: *const u32,
    dates: *const f64,
    count: usize,
    route: *mut RouteDesc,
    legs: *mut LegDesc,
    capacity: usize,
) -> i32 {
    guard(|| {
        let desc = read(desc, "problem")?;
        let (bodies, dates) = (slice(bodies, count, MAX_ROUTE, "bodies")?, slice(dates, count, MAX_ROUTE, "dates")?);
        let (sys, prob, bodies, dates) = given_route(&*system(handle)?, desc, bodies, dates)?;
        write_route(&grid_route(&sys, &prob, &bodies, &dates)?, route, legs, capacity)
    })
}

#[no_mangle]
pub unsafe extern "C" fn yb_refiner_create(
    handle: u64,
    desc: *const ProblemDesc,
    bodies: *const u32,
    dates: *const f64,
    count: usize,
    seed: u64,
    out: *mut u64,
) -> i32 {
    guard(|| {
        let desc = read(desc, "problem")?;
        check_out(out, "out")?;
        let names = slice(bodies, count, MAX_ROUTE, "bodies")?;
        let dates = slice(dates, count, MAX_ROUTE, "dates")?;
        let (sys, prob, bodies, dates) = given_route(&*system(handle)?, desc, names, dates)?;
        let refiner = Refiner::new_in(&sys, &prob, &bodies, &dates, seed);
        let seed_score = refiner.legs(&refiner.seed()).map_or(f64::INFINITY, |(b, _)| b.score() * 1000.0);
        let state = RefinerState { refiner, bodies: names.to_vec(), seed_score };
        *out = store(Object::Refiner(Arc::new(Mutex::new(state))));
        Ok(())
    })
}

fn use_refiner(state: &Mutex<RefinerState>) -> Res<MutexGuard<'_, RefinerState>> {
    match state.try_lock() {
        Ok(guard) => Ok(guard),
        Err(TryLockError::WouldBlock) => fail(BUSY, "the refiner is in use on another thread"),
        Err(TryLockError::Poisoned(_)) => fail(INTERNAL, "the refiner failed earlier"),
    }
}

#[no_mangle]
pub unsafe extern "C" fn yb_refiner_evolve(handle: u64, generations: u32, monitor: u64, out: *mut Refinement) -> i32 {
    guard(|| {
        let state = refiner(handle)?;
        let watch = Watch::new(monitor)?;
        let mut state = use_refiner(&state)?;
        for k in 0..generations {
            if watch.cancelled() {
                return stopped_early();
            }
            state.refiner.evolve(1);
            watch.write(|p| {
                p.share = f64::from(k + 1) / f64::from(generations);
                p.best_score = state.refiner.best_score();
            });
        }
        if !out.is_null() {
            *out = Refinement {
                generations: state.refiner.generation() as u64,
                evaluations: state.refiner.evaluations() as u64,
                rounds: state.refiner.rounds() as u64,
                seed_score: state.seed_score,
                best_score: state.refiner.best_score(),
            };
        }
        Ok(())
    })
}

#[no_mangle]
pub unsafe extern "C" fn yb_refiner_best(handle: u64, route: *mut RouteDesc, legs: *mut LegDesc, capacity: usize) -> i32 {
    guard(|| {
        let state = refiner(handle)?;
        let state = use_refiner(&state)?;
        let Some((b, found)) = state.refiner.legs(&state.refiner.best()) else {
            return fail(NO_SOLUTION, "no trajectory follows this route");
        };
        let costs = Costs {
            departure: b.departure,
            flybys: 0.0,
            burns: b.dsms.iter().sum(),
            arrival: b.arrival,
            time: b.time,
            vinf_launch: b.vinf_launch,
            vinf_arrive: b.vinf_arrive,
        };
        write_route(&describe(&state.bodies, &costs, &found), route, legs, capacity)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_panic_becomes_a_status() {
        let status = guard(|| panic!("table {} is missing", 7));
        assert_eq!(status, INTERNAL);
        let mut buffer = [0 as c_char; 64];
        let n = unsafe { yb_last_error(buffer.as_mut_ptr(), buffer.len()) };
        let text: Vec<u8> = buffer[..n - 1].iter().map(|&c| c as u8).collect();
        assert_eq!(std::str::from_utf8(&text).unwrap(), "engine fault: table 7 is missing");
        // Cut short, it still ends with a zero.
        let mut small = [1 as c_char; 8];
        assert_eq!(unsafe { yb_last_error(small.as_mut_ptr(), small.len()) }, n);
        assert_eq!(small[7], 0);
    }

    #[test]
    fn layouts_have_no_hidden_padding() {
        // Every struct is made of 8-byte values and pairs of 4-byte ones, so compilers agree on it.
        use std::mem::size_of;
        assert_eq!(size_of::<Vec3>(), 24);
        assert_eq!(size_of::<Elements>(), 72);
        assert_eq!(size_of::<Body>(), 104);
        assert_eq!(size_of::<ProblemDesc>(), 4 * 4 + 11 * 8 + 2 * 8 + 5 * 8);
        assert_eq!(size_of::<GridDesc>(), 48);
        assert_eq!(size_of::<RouteDesc>(), 88);
        assert_eq!(size_of::<LegDesc>(), 8 + 6 * 8 + 9 * 24);
        assert_eq!(size_of::<ProgressDesc>(), 6 * 8 + 4 * (MAX_ROUTE + 2));
        assert_eq!(size_of::<Refinement>(), 40);
    }
}
