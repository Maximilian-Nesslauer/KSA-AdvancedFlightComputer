//! Prints solar system results at full precision, to compare the engine before and after a change.
//! tests/data/original_results.json holds its output from the engine at be77cd2.
//!
//! cargo run --release --example freeze > after.txt

use engine::mga::{search, search_sequence, Problem, Progress, Route};
use engine::mga1dsm::Refiner;

fn print(case: &str, routes: &[Route]) {
    for r in routes {
        let c = &r.cost;
        println!("R {case} {:?} {:?} {:?} {:?} {:?} {:?} {:?}", r.bodies, r.dates, r.grid_score, c.departure, c.flybys, c.arrival, c.score());
    }
}

fn main() {
    // From, to, launch window, most flybys, capture, time cost, longest leg, step, margin.
    #[allow(clippy::too_many_arguments)]
    let problem = |from, to, launch_start, launch_end, max_flybys, capture, time_cost, max_tof, step, margin| Problem {
        from, to, launch_start, launch_end, max_flybys, capture, time_cost, max_tof, step, margin,
    };
    let cases = [
        ("ej", problem(2, 4, 10957.5, 11687.5, 2, true, 0.0, 2500.0, 10.0, 0.15)),
        ("es", problem(2, 5, 9800.0, 11000.0, 3, true, 0.0, 4000.0, 12.0, 0.15)),
        ("em", problem(2, 3, 9600.0, 11000.0, 1, false, 0.001, 900.0, 8.0, 0.3)),
        ("eme", problem(2, 0, 9600.0, 10300.0, 2, true, 0.0, 900.0, 6.0, 0.3)),
        ("mev", problem(0, 1, 9600.0, 9900.0, 2, true, 0.0, 500.0, 4.0, 0.3)),
        ("un", problem(2, 7, 9800.0, 10900.0, 2, false, 0.0, 9000.0, 30.0, 0.2)),
    ];
    for (name, case) in &cases {
        let mut last = Progress::default();
        let routes = search(case, &mut |p| last = p.clone());
        print(name, &routes);
        println!("P {name} {} {} {} {}", last.nodes, last.pruned, last.sequences, last.lambert);
    }
    let cassini = search_sequence(&problem(2, 5, -1095.5, -548.5, 4, true, 0.0, 3650.0, 5.0, 0.0), &[1, 1, 2, 4, 5]);
    print("cass", &cassini);
    print("mars", &search_sequence(&problem(2, 3, 9496.5, 11322.5, 0, true, 0.0, 500.0, 5.0, 0.0), &[3]));

    let mut islands = [
        (Refiner::new(vec![2, 1, 1, 2, 4, 5], cassini[0].dates.clone(), -1095.5, -548.5, true, 0.0, 3650.0, 5.0, 1), 400),
        (Refiner::new(vec![2, 4, 5], vec![10_200.0, 10_700.0, 13_200.0], 9_800.0, 10_600.0, true, 200.0, 4_000.0, 10.0, 7), 700),
    ];
    for (k, (r, generations)) in islands.iter_mut().enumerate() {
        r.evolve(*generations);
        print!("S {:?} {:?} {:?}", r.seed(), r.best(), r.best_score());
        println!("{}", if k == 1 { format!(" {}", r.rounds()) } else { String::new() });
    }
}
