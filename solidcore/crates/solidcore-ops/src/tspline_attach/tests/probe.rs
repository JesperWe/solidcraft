use super::*;
use crate::tspline_sheet::sheet_record;

fn list(name: &str, d: &str) -> Vec<f64> {
    std::env::var(name)
        .unwrap_or(d.into())
        .split(',')
        .map(|x| x.parse().unwrap())
        .collect()
}

fn rot(p: [f64; 3], on: bool) -> [f64; 3] {
    if !on {
        return p;
    }
    let (s, c) = det::sin_cos(0.7);
    let (t, d) = det::sin_cos(0.4);
    let q = [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]];
    [q[0], d * q[1] - t * q[2], t * q[1] + d * q[2]]
}

#[test]
fn p1() {
    crate::test_corpus::rig_fixes();
    let (mut ok, mut n) = ([0; 3], 0);
    for radius in list(
        "R",
        "1,2,3,4,5,6,7,8,9,10,11,12,13,16,20,25,30,32,40,50,64,80,100,128,500",
    ) {
        let l = flat_side(&pentagon(radius, 0.0), 1).length;
        let ts = pentagon(radius, -l / 8.0);
        for (name, rec, chain) in &tube_halves(&flat_side(&ts, 1)) {
            n += 1;
            for order in 0..=2 {
                let tie = Tie {
                    side: Side::T1,
                    order,
                    target: rec,
                    chain: chain.clone(),
                    pins: vec![],
                };
                let line = match attached_sheet_on(&ts, &[(0, tie)]) {
                    Ok(o) => {
                        let s = &o.seams[0];
                        let good = s.exact
                            && s.gap < 1e-9 * radius.max(1.0)
                            && (order < 1 || s.angle < 1e-7)
                            && (order < 2 || s.curvature * radius < 1e-6);
                        if good {
                            ok[order] += 1;
                        }
                        format!(
                            "{} exact {} gap {:.1e} ang {:.1e} curv {:.1e}",
                            if good { "ok" } else { "BAD" },
                            s.exact,
                            s.gap,
                            s.angle,
                            s.curvature
                        )
                    }
                    Err(e) => format!("REFUSED {e}"),
                };
                println!("P1 R{radius} {name} G{order} {line}");
            }
        }
    }
    println!("P1 total {ok:?} of {n}");
}

#[test]
fn p3() {
    crate::session::set_thread_fixes(solidcore::kernel::UpstreamFixes::NAMES.iter().copied())
        .unwrap();
    let modes = std::env::var("M").unwrap_or("in,out,sym".into());
    for r in list("R", "1,2,3,4,5,7,10,13,20,30,50,100") {
        for (m, t, s) in [
            ("in", -r / 60.0, false),
            ("out", r / 60.0, false),
            ("sym", r / 40.0, true),
        ] {
            if !modes.split(',').any(|x| x == m) {
                continue;
            }
            let body = capped_tube(r);
            let st = std::time::Instant::now();
            let made = crate::offset::thicken(&body, t, s);
            let ms = st.elapsed().as_millis();
            let out = match made {
                Ok(()) => match body.check(crate::check::CheckLevel::All) {
                    Ok(rep) if rep.is_valid() => format!(
                        "ok implicit {} poles {} sliv {} c0 {}",
                        implicit_offsets(&body),
                        internal_poles(&body).len(),
                        edge_sliver_report(&body).len(),
                        c0_knot_slivers(&body).len()
                    ),
                    x => format!("BAD {x:?}").chars().take(400).collect(),
                },
                Err(e) => format!("REFUSED {e} {:?}", crate::session::take_failure_detail())
                    .chars()
                    .take(400)
                    .collect(),
            };
            println!("P3 r{r} {m} {ms}ms {out}");
        }
    }
}

#[test]
fn p4() {
    crate::test_corpus::rig_fixes();
    let orders = list("O", "1,2");
    let spans = list("N", "2,4");
    for size in list("R", "1,3,10,80,300") {
        for &turn in &list("T", "0") {
            for delta in list("D", "0,1e-9,1e-6,1e-4,1e-2") {
                for &n in &spans {
                    for &o in &orders {
                        for shape in std::env::var("S").unwrap_or("line,arc".into()).split(',') {
                            let k = size;
                            let t = turn != 0.0;
                            let far = if t { [130.0, -812.0, 55.5] } else { [0.0; 3] };
                            let at = |x: f64, y: f64, z: f64| {
                                let p = rot([x, y, z], t);
                                [p[0] + far[0], p[1] + far[1], p[2] + far[2]]
                            };
                            let dir = |x: f64, y: f64, z: f64| rot([x, y, z], t);
                            let m = 0.5 * k + delta;
                            // a line, then a line or an arc tangent to it
                            let chain: Vec<Profile> = if shape == "line" {
                                vec![
                                    Profile::Line {
                                        start: at(0.0, 0.0, 0.0),
                                        end: at(m, 0.0, 0.0),
                                    },
                                    Profile::Line {
                                        start: at(m, 0.0, 0.0),
                                        end: at(k, 0.0, 0.0),
                                    },
                                ]
                            } else {
                                vec![
                                    Profile::Line {
                                        start: at(0.0, 0.0, 0.0),
                                        end: at(m, 0.0, 0.0),
                                    },
                                    Profile::Arc {
                                        center: at(m, 0.5 * k, 0.0),
                                        axis: dir(0.0, 0.0, 1.0),
                                        reference: dir(0.0, -1.0, 0.0),
                                        radius: 0.5 * k,
                                        start: 0.0,
                                        end: 1.0,
                                    },
                                ]
                            };
                            let base = extrude(
                                &chain,
                                dir(0.0, 0.0, 1.0),
                                0.4 * k,
                                0.0,
                                DraftCorner::Round,
                                false,
                            )
                            .unwrap();
                            let rec = base.to_record().unwrap().0;
                            let end = if shape == "line" {
                                at(k, 0.0, 0.0)
                            } else {
                                let (s, c) = det::sin_cos(1.0);
                                at(m + 0.5 * k * s, 0.5 * k * (1.0 - c), 0.0)
                            };
                            let mid = at(m, 0.0, 0.0);
                            let near = |tol: f64, p: [f64; 3], q: [f64; 3]| {
                                (0..3).all(|i| (p[i] - q[i]).abs() < tol)
                            };
                            let find = |a: [f64; 3], b: [f64; 3]| {
                                rec.edges
                                    .iter()
                                    .enumerate()
                                    .find_map(|(i, e)| {
                                        let [v0, v1] =
                                            e.vertices.map(|v| rec.vertices[v as usize].point);
                                        if near(1e-7, v0, a) && near(1e-7, v1, b) {
                                            Some((i, true))
                                        } else if near(1e-7, v0, b) && near(1e-7, v1, a) {
                                            Some((i, false))
                                        } else {
                                            None
                                        }
                                    })
                                    .unwrap()
                            };
                            let links = vec![find(at(0.0, 0.0, 0.0), mid), find(mid, end)];
                            let ts = TSpline::flat_cage([k, 0.4 * k], [n as usize, 3], 3).unwrap();
                            let pts: Vec<solidcore_record::Vec3> = ts
                                .points()
                                .iter()
                                .map(|p| {
                                    let q = at(p.x, 0.0, p.y - 0.5 * k);
                                    solidcore_record::Vec3::new(q[0], q[1], q[2])
                                })
                                .collect();
                            let ctrl =
                                solidcore_nurbs::tspline::weighted_points(&pts, &ts.weights())
                                    .unwrap();
                            let ts = TSpline::from_charts(
                                ts.degree(),
                                &ts.chart_defs(),
                                ts.joins(),
                                ctrl,
                            )
                            .unwrap();
                            let tie = Tie {
                                side: Side::T1,
                                order: o as usize,
                                target: &rec,
                                chain: links,
                                pins: vec![],
                            };
                            let tag = format!("P4 {shape} k{k} turn{t} d{delta} n{n} G{o}");
                            match attached_sheet(&ts, &[tie]) {
                                Err(e) => println!("{tag} REFUSED-ATTACH {e}"),
                                Ok(s) => {
                                    let seam = &s.seams[0];
                                    let r = sheet_record(&s.faces, rec.tolerance).unwrap();
                                    let body = Body::from_record(&r, false).unwrap().0;
                                    let b0 = body
                                        .check(crate::check::CheckLevel::All)
                                        .map(|x| x.is_valid());
                                    let st = std::time::Instant::now();
                                    let made = crate::offset::thicken(&body, 0.01 * k, false);
                                    let ms = st.elapsed().as_millis();
                                    let out = match made {
                                        Ok(()) => match body.check(crate::check::CheckLevel::All) {
                                            Ok(rep) if rep.is_valid() => "ok".to_string(),
                                            x => format!("BAD {x:?}"),
                                        },
                                        Err(e) => format!(
                                            "REFUSED {e} {:?}",
                                            crate::session::take_failure_detail()
                                        ),
                                    };
                                    println!("{tag} faces {} exact {} gap {:.0e} ang {:.0e} curv {:.0e} sheet {b0:?} {ms}ms {}", s.faces.len(), seam.exact, seam.gap, seam.angle, seam.curvature, out.chars().take(300).collect::<String>());
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
