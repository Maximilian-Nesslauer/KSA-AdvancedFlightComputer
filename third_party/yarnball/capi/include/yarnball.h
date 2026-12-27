/* Trajectory search engine, C interface.
 *
 * Units are SI: metres, seconds, radians, and m^3/s^2 for gravitational parameters. Times count
 * from an epoch of the caller's choice, the one the orbital elements belong to. Positions and
 * velocities are in the frame of those elements, centred on the central body.
 *
 * Handles are ids, not pointers: a handle that is wrong, freed or of another kind is refused with
 * YB_BAD_HANDLE, and freeing one that another thread is using lets that call finish first.
 *
 * Every function may be called from any thread. Each that can fail returns a yb_status and, when
 * that is negative, leaves a message for yb_last_error on the same thread. Outputs are written only
 * on YB_OK. No panic crosses this interface. */
#ifndef YARNBALL_H
#define YARNBALL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Changes whenever a struct or a function here changes meaning or layout. */
#define YB_ABI_VERSION 2
/* Most bodies on a route, both ends included. */
#define YB_MAX_ROUTE 14
/* Most bodies in a system. */
#define YB_MAX_BODIES 256
/* Most cells in a porkchop grid. */
#define YB_MAX_CELLS 4000000
/* Most steps of either axis of a table of arrival prices. */
#define YB_MAX_ARRIVAL_STEPS 1024

typedef int32_t yb_status;
#define YB_OK 0
/* Stopped by yb_monitor_cancel. */
#define YB_CANCELLED 1
#define YB_NULL_POINTER (-1)
#define YB_BAD_ARGUMENT (-2)
#define YB_BAD_HANDLE (-3)
#define YB_BUFFER_TOO_SMALL (-4)
/* The tables would pass max_memory, or memory ran out. */
#define YB_OUT_OF_MEMORY (-5)
/* No trajectory joins the bodies on those dates. */
#define YB_NO_SOLUTION (-6)
/* The refiner is in use on another thread. */
#define YB_BUSY (-7)
/* A fault inside the engine. The handles involved should be freed. */
#define YB_INTERNAL (-8)

typedef uint64_t yb_handle;

typedef struct { double x, y, z; } yb_vec3;

typedef struct {
    double semi_major_axis;
    double eccentricity;
    double inclination;
    double raan;
    double arg_periapsis;
    double mean_anomaly;
    double mean_motion; /* rad/s; 0 to take it from the semi-major axis */
    double raan_rate;   /* rad/s */
    double arg_periapsis_rate;
} yb_elements;

typedef struct {
    yb_elements orbit;
    double mu;          /* 0 for a craft or a station */
    double radius;
    double safe_radius; /* lowest flyby periapsis, from the centre */
    double soi;         /* 0 for Laplace's sphere of influence */
} yb_body;

typedef struct {
    uint32_t from, to; /* body indexes */
    uint32_t max_flybys;
    uint32_t capture;  /* 1 to capture at the target, 0 to fly past it */
    double launch_start, launch_end;
    double max_tof;    /* longest leg, and the latest arrival after launch_end */
    double step;       /* of the date grid */
    double time_cost;  /* m/s per second of flight */
    double margin;     /* keep routes within this fraction of the best score */
    /* Orbit left at the departure and entered at the target: periapsis radius (0 for the lowest
     * flyby radius) and eccentricity. Bodies without gravity ignore it. */
    double parking_radius, parking_e;
    double capture_radius, capture_e;
    uint64_t max_memory; /* bytes of tables a search may hold; 0 for 1 GiB */
    /* Prices of an arrival at the target in m/s, in place of the burn into the capture orbit, for a
     * target that is only a stop on the way: null for none. Row i is at the excess speed
     * arrival_top_speed * (i / arrival_speeds)^2, and column j at the angle
     * pi/2 * (j / arrival_tilts)^2 from the plane with the normal arrival_pole, on either side.
     * (arrival_speeds + 1) * (arrival_tilts + 1) values, index i * (arrival_tilts + 1) + j. The call
     * copies them. arrival_dv of a route is then this price. */
    const double *arrival_dv;
    uint32_t arrival_speeds, arrival_tilts;
    double arrival_top_speed;
    yb_vec3 arrival_pole;
    /* Beside its best route a sequence also keeps up to two of about the same price whose arrivals
     * differ by this angle or more; 0 for none. */
    double arrival_variety;
} yb_problem;

typedef struct {
    uint32_t from, to;
    uint32_t n_dep, n_tof;
    double dep_start, dep_end;
    double tof_min, tof_max;
} yb_grid;

/* Speeds in m/s. */
typedef struct {
    uint32_t bodies; /* on the route, both ends included */
    uint32_t reserved;
    double departure_dv;
    double flyby_dv; /* all powered flybys */
    double burn_dv;  /* all deep-space burns */
    double arrival_dv;
    double total_dv;
    double score;    /* total_dv plus the cost of flight time */
    double vinf_launch, vinf_arrive;
    double depart, arrive;
} yb_route;

/* One leg: leave a body, coast, burn, fly on to the next body. A grid route burns only at its
 * flybys, so there the burn is zero and at the start. */
typedef struct {
    uint32_t body_from, body_to;
    double depart, burn, arrive;
    yb_vec3 body1_position, body1_velocity;
    yb_vec3 velocity1;     /* of the craft, leaving */
    yb_vec3 burn_position;
    yb_vec3 velocity_before, velocity_after; /* the burn */
    yb_vec3 body2_position, body2_velocity;
    yb_vec3 velocity2;     /* of the craft, arriving */
    /* The flyby this leg starts with; zeros on the first leg. */
    double flyby_dv;
    double flyby_radius;   /* periapsis, from the centre */
    double flyby_turn;
} yb_leg;

typedef struct {
    double share;      /* of the work, 0 to 1; a rough guide for a search */
    double best_score; /* m/s, infinite until a route is found */
    uint64_t branches, pruned, sequences, arcs;
    uint32_t route_length; /* of the sequence being searched */
    uint32_t route[YB_MAX_ROUTE];
    uint32_t reserved;
} yb_progress;

typedef struct {
    uint64_t generations, evaluations, rounds;
    double seed_score, best_score; /* m/s */
} yb_refinement;

uint32_t yb_abi_version(void);

/* Copies this thread's last error message, cut to `capacity` bytes and always ended with a zero.
 * Returns the bytes the whole message needs. UTF-8. */
size_t yb_last_error(char *buffer, size_t capacity);

/* Objects alive, for finding leaks. */
size_t yb_live_handles(void);

/* Frees any object. */
yb_status yb_free(yb_handle handle);

/* The elliptical orbit through a state around a body with parameter `mu`. */
yb_status yb_elements_from_state(double mu, const yb_vec3 *position, const yb_vec3 *velocity, yb_elements *out);

/* A central body and what orbits it. Transfers go the way that is prograde about `pole`, which is
 * +z if null. */
yb_status yb_system_create(double mu, const yb_vec3 *pole, const yb_body *bodies, size_t count, yb_handle *out);

/* The Sun and its eight planets, epoch J2000, with the engine's original assumptions. */
yb_status yb_system_solar(yb_handle *out);

/* Where a body is, for checking a system against its source. */
yb_status yb_system_state(yb_handle system, uint32_t body, double time, yb_vec3 *position, yb_vec3 *velocity);

/* Follows and cancels work on another thread. Good for one job: once cancelled it stays so. */
yb_status yb_monitor_create(yb_handle *out);
yb_status yb_monitor_cancel(yb_handle monitor);
yb_status yb_monitor_read(yb_handle monitor, yb_progress *out);

/* Excess speeds over a grid of dates, n_dep * n_tof values each, index = tof * n_dep + dep. NaN
 * where there is no transfer. `monitor` may be 0, here and below. */
yb_status yb_porkchop(yb_handle system, const yb_grid *grid, yb_handle monitor,
                      double *vinf_dep, double *vinf_arr, size_t length);

/* Searches flyby sequences, or, if `count` is not 0, the launch windows of the one fixed `sequence`
 * (the bodies after the departure, ending at the target; max_flybys and margin are then ignored).
 * `out` is a list of routes, cheapest first, perhaps empty. */
yb_status yb_search(yb_handle system, const yb_problem *problem, const uint32_t *sequence, size_t count,
                    yb_handle monitor, yb_handle *out);
yb_status yb_routes_count(yb_handle routes, uint32_t *out);
/* `legs` takes bodies - 1 of them. With `legs` null only the route is written. */
yb_status yb_routes_get(yb_handle routes, uint32_t index, yb_route *route, yb_leg *legs, size_t capacity);

/* The route through `bodies` on `dates`, `count` of each. Only the costs of `problem` are used. */
yb_status yb_route_compute(yb_handle system, const yb_problem *problem, const uint32_t *bodies, const double *dates,
                           size_t count, yb_route *route, yb_leg *legs, size_t capacity);

/* Refines a route with one deep-space burn per leg and unpowered flybys. One refiner is one island;
 * run several with different seeds for more searching. */
yb_status yb_refiner_create(yb_handle system, const yb_problem *problem, const uint32_t *bodies, const double *dates,
                            size_t count, uint64_t seed, yb_handle *out);
/* `out` may be null. On YB_CANCELLED the best found so far stays available. */
yb_status yb_refiner_evolve(yb_handle refiner, uint32_t generations, yb_handle monitor, yb_refinement *out);
yb_status yb_refiner_best(yb_handle refiner, yb_route *route, yb_leg *legs, size_t capacity);

#ifdef __cplusplus
}
#endif
#endif
