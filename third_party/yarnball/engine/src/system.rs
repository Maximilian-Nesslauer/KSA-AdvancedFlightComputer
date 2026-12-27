//! A central body, the bodies in orbit around it, and the assumptions the searches make about them.
//!
//! `System::solar` is the Sun and its planets with the engine's original constants. Any other
//! system (a planet's moons, a game's own bodies) is built with `System::new`, where every
//! assumption is scaled from the orbits themselves.

use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use crate::bodies::{planets, Planet};
use crate::lambert::{dot, lambert_about, norm, transfer_angle_about, V3};
use crate::mga::{CAPTURE_E, DISTINCT_LAUNCH_DAYS, FAST_TRANSFER_KMS, PARKING_ALT_KM};
use crate::mga1dsm::VINF_BOUNDS_KMS;
use crate::{AU_KM, DAY_S, MU_SUN_KM};

/// Weakest body worth searching flybys of: the fastest v∞ change it can give, which is the circular
/// speed at its lowest flyby radius, as a share of its orbital speed. In the solar system this
/// leaves out Mercury alone (6%, against 14% for Mars, the next).
pub const MIN_FLYBY_SHARE: f64 = 0.08;
/// Speed of the quickest legs in a scaled system, as a multiple of the circular speed at the mean
/// of the two orbits. Voyager 2 averaged about 2.4 from Uranus to Neptune.
const FAST_TRANSFER_CIRCULAR: f64 = 3.0;
/// Launch v∞ range in a scaled system, as a share of the departure body's orbital speed. The solar
/// range is 8% to 40% of Earth's.
const VINF_SHARE: (f64, f64) = (0.01, 0.4);
/// Seed changes in time in a scaled system, as a share of the shortest period on the route: three
/// days in Earth's year.
const NUDGE_SHARE: f64 = 3.0 / 365.25;

/// Periapsis of the orbit a craft leaves or captures into.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Periapsis {
    /// Height above the body's radius, km.
    Altitude(f64),
    /// Distance from the body's centre, km.
    Radius(f64),
    /// The body's lowest allowed flyby periapsis.
    Lowest,
}

/// An orbit around a planet, burnt from or into at periapsis.
#[derive(Clone, Copy, Debug)]
pub struct Orbit {
    pub periapsis: Periapsis,
    pub e: f64,
}

impl Orbit {
    /// Burn at periapsis between this orbit and a hyperbola with excess speed `vinf`, km/s. At a
    /// body without gravity (a craft or a station) it is the whole relative speed.
    pub fn burn(&self, p: &Planet, vinf: f64) -> f64 {
        if p.mu <= 0.0 {
            return vinf;
        }
        let r = match self.periapsis {
            Periapsis::Altitude(h) => p.radius_km + h,
            Periapsis::Radius(r) => r,
            Periapsis::Lowest => p.safe_radius * p.radius_km,
        };
        ((vinf * vinf + 2.0 * p.mu / r).sqrt() - (p.mu * (1.0 + self.e) / r).sqrt()).abs()
    }
}

/// Price of an arrival at the target by its speed and its angle to a plane, in place of a capture burn.
/// For a target that is only a stop on the way, such as the planet of a moon: what comes after it
/// depends on the direction of the arrival, and the search has to know.
#[derive(Clone, Debug)]
pub struct Arrival {
    /// Normal of the plane, of length 1.
    pub pole: V3,
    /// Speed of the last row, km/s. Row `i` of `speeds` is at `top_kms * (i / speeds)^2`.
    pub top_kms: f64,
    pub speeds: usize,
    /// Column `j` of `tilts` is at 90 deg times `(j / tilts)^2` from the plane, on either side.
    pub tilts: usize,
    /// km/s, `(speeds + 1) * (tilts + 1)` values, index `i * (tilts + 1) + j`.
    pub price: Vec<f64>,
    /// Routes of one sequence whose arrivals differ by this angle (radians) are kept beside its best
    /// one when they cost about the same. 0 keeps the best one only.
    pub variety: f64,
}

impl Arrival {
    /// Price of arriving with the excess velocity `v`, km/s. Faster than the table counts as its last row.
    pub fn of(&self, v: V3) -> f64 {
        let speed = norm(v);
        let tilt = if speed > 0.0 { (dot(v, self.pole) / speed).clamp(-1.0, 1.0).asin().abs() } else { 0.0 };
        let cell = |share: f64, n: usize| {
            let x = share.sqrt() * n as f64;
            let i = (x as usize).min(n - 1);
            (i, (x - i as f64).min(1.0))
        };
        let ((i, x), (j, y)) = (cell(speed / self.top_kms, self.speeds), cell(tilt / FRAC_PI_2, self.tilts));
        let row = |i: usize| {
            let c = i * (self.tilts + 1) + j;
            self.price[c] * (1.0 - y) + self.price[c + 1] * y
        };
        row(i) * (1.0 - x) + row(i + 1) * x
    }
}

/// Assumptions that shape the searches. `None` scales the value from the orbits involved.
#[derive(Clone, Copy, Debug)]
pub struct Tuning {
    /// Speed of the quickest legs between different planets, km/s.
    pub fast_transfer_kms: Option<f64>,
    /// Routes launching closer together than this count as the same launch window, days.
    pub distinct_launch_days: Option<f64>,
    /// Launch v∞ range for refinement, km/s; widened if a seed needs more.
    pub vinf_bounds_kms: Option<(f64, f64)>,
    /// Size of the changes to a refinement seed's times, days.
    pub nudge_days: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct System {
    /// Gravitational parameter of the central body, km³/s².
    pub mu: f64,
    /// Days a circular orbit of 1 AU takes.
    pub(crate) year_days: f64,
    pub bodies: Vec<Planet>,
    /// Transfers go the way that is prograde about this direction.
    pub pole: V3,
    pub parking: Orbit,
    pub capture: Orbit,
    /// Prices captures at the target instead of `capture`.
    pub arrival: Option<Arc<Arrival>>,
    pub tuning: Tuning,
}

/// Days a circular orbit of 1 AU takes around a body with parameter `mu` (km³/s²).
pub(crate) fn year_days(mu: f64) -> f64 {
    TAU * (AU_KM.powi(3) / mu).sqrt() / DAY_S
}

impl System {
    /// The Sun and its planets, with the engine's original assumptions.
    pub fn solar() -> Self {
        System {
            mu: MU_SUN_KM,
            year_days: 365.25,
            bodies: planets(),
            pole: [0.0, 0.0, 1.0],
            parking: Orbit { periapsis: Periapsis::Altitude(PARKING_ALT_KM), e: 0.0 },
            capture: Orbit { periapsis: Periapsis::Lowest, e: CAPTURE_E },
            arrival: None,
            tuning: Tuning {
                fast_transfer_kms: Some(FAST_TRANSFER_KMS),
                distinct_launch_days: Some(DISTINCT_LAUNCH_DAYS),
                vinf_bounds_kms: Some(VINF_BOUNDS_KMS),
                nudge_days: Some(3.0),
            },
        }
    }

    /// Any central body, with `bodies` made by `Planet::orbiting` for the same `mu` (km³/s²). Craft
    /// leave from and capture into the lowest circular orbit unless `parking` or `capture` is changed.
    pub fn new(mu: f64, bodies: Vec<Planet>) -> Self {
        System {
            mu,
            year_days: year_days(mu),
            bodies,
            pole: [0.0, 0.0, 1.0],
            parking: Orbit { periapsis: Periapsis::Lowest, e: 0.0 },
            capture: Orbit { periapsis: Periapsis::Lowest, e: 0.0 },
            arrival: None,
            tuning: Tuning { fast_transfer_kms: None, distinct_launch_days: None, vinf_bounds_kms: None, nudge_days: None },
        }
    }

    /// Cost of capturing at `target` from the excess velocity `v`, km/s.
    pub(crate) fn capture_dv(&self, target: &Planet, v: V3) -> f64 {
        match &self.arrival {
            Some(a) => a.of(v),
            None => self.capture.burn(target, norm(v)),
        }
    }

    pub(crate) fn lambert(&self, r1: V3, r2: V3, tof_s: f64) -> Option<(V3, V3)> {
        lambert_about(r1, r2, tof_s, self.mu, self.pole)
    }

    pub(crate) fn transfer_angle(&self, r1: V3, r2: V3) -> f64 {
        transfer_angle_about(r1, r2, self.pole)
    }

    /// Circular speed at `a_au`, km/s.
    fn circular_kms(&self, a_au: f64) -> f64 {
        (self.mu / (a_au * AU_KM)).sqrt()
    }

    /// Half the period of the transfer ellipse between circular orbits, days.
    pub fn hohmann_days(&self, a: usize, b: usize) -> f64 {
        0.5 * self.year_days * (0.5 * (self.bodies[a].a_au + self.bodies[b].a_au)).powf(1.5)
    }

    /// Time between repeats of the same relative position, days. Infinite for equal periods.
    pub fn synodic_days(&self, a: usize, b: usize) -> f64 {
        1.0 / (1.0 / self.bodies[a].period_days() - 1.0 / self.bodies[b].period_days()).abs()
    }

    pub(crate) fn fast_transfer_kms(&self, a: usize, b: usize) -> f64 {
        self.tuning.fast_transfer_kms.unwrap_or_else(|| {
            FAST_TRANSFER_CIRCULAR * self.circular_kms(0.5 * (self.bodies[a].a_au + self.bodies[b].a_au))
        })
    }

    pub(crate) fn distinct_launch_days(&self, from: usize, to: usize) -> f64 {
        self.tuning
            .distinct_launch_days
            .unwrap_or_else(|| (0.25 * self.synodic_days(from, to)).min(0.5 * self.bodies[from].period_days()))
    }

    /// Launch v∞ range for refining a seed that launches with `vinf` (km/s, 0 if not known).
    pub(crate) fn vinf_bounds_kms(&self, from: usize, vinf: f64) -> (f64, f64) {
        match self.tuning.vinf_bounds_kms {
            Some((lo, hi)) => (lo, hi.max(1.2 * vinf)),
            None => {
                let v = self.circular_kms(self.bodies[from].a_au);
                let lo = VINF_SHARE.0 * v;
                (if vinf > 0.0 { lo.min(0.8 * vinf) } else { lo }, (VINF_SHARE.1 * v).max(1.2 * vinf))
            }
        }
    }

    pub(crate) fn nudge_days(&self, bodies: &[usize]) -> f64 {
        self.tuning.nudge_days.unwrap_or_else(|| {
            NUDGE_SHARE * bodies.iter().map(|&b| self.bodies[b].period_days()).fold(f64::INFINITY, f64::min)
        })
    }

    /// Whether a flyby of body `k` can change a route by enough to be worth searching.
    pub fn worth_flying_past(&self, k: usize) -> bool {
        let p = &self.bodies[k];
        p.can_be_flown_past() && (p.mu / (p.safe_radius * p.radius_km)).sqrt() >= MIN_FLYBY_SHARE * self.circular_kms(p.a_au)
    }
}
