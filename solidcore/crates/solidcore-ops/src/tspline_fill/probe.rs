//! Experiment only (never shipped): a cage made elsewhere put through the fill's real attachment,
//! its faces, seams and thickened solids written out. One JSON job in `PROBE_IN`, the answer in
//! `PROBE_OUT`.
#![allow(clippy::all, clippy::pedantic, clippy::disallowed_methods, clippy::unwrap_used)]

use super::*;
use serde_json::{json, Value};
use solidcore_nurbs::tspline::TSpline;
use solidcore_record::Vec3 as P3;

fn p3(v: &Value) -> [f64; 3] {
    let a = v.as_array().unwrap();
    [0, 1, 2].map(|i| a[i].as_f64().unwrap())
}

fn with_points(cage: &TSpline, pts: &[P3]) -> TSpline {
    let h = solidcore_nurbs::tspline::weighted_points(pts, &vec![1.0; pts.len()]).unwrap();
    TSpline::from_charts(cage.degree(), &cage.chart_defs(), cage.joins(), h).unwrap()
}

fn net(s: &solidcore_nurbs::spline::NurbsSurface, rect: [[f64; 2]; 2]) -> Value {
    let [nu, nv] = s.count();
    let c: Vec<[f64; 4]> = (0..nu)
        .flat_map(|i| (0..nv).map(move |j| (i, j)))
        .map(|(i, j)| {
            let h = s.point(i, j);
            [h.x, h.y, h.z, h.w]
        })
        .collect();
    json!({"deg": s.degree(), "knots": s.knots(), "n": [nu, nv], "c": c, "rect": rect})
}

/// One thread: the machine is shared.
struct Alone;
impl solidcore_par::Pool for Alone {
    fn threads(&self) -> usize { 1 }
    fn run(&self, copies: usize, work: &(dyn Fn(usize) + Sync)) -> Vec<bool> { (0..copies).map(|i| { work(i); true }).collect() }
}

#[test]
#[ignore = "an experiment's driver"]
fn probe() {
    solidcore_par::install(&Alone);
    crate::test_corpus::rig_fixes();
    let job: Value =
        serde_json::from_str(&std::fs::read_to_string(std::env::var("PROBE_IN").unwrap()).unwrap())
            .unwrap();
    let out = answer(&job).unwrap_or_else(|e| json!({"err": format!("{e:?}")}));
    std::fs::write(std::env::var("PROBE_OUT").unwrap(), out.to_string()).unwrap();
}

fn answer(job: &Value) -> Result<Value> {
    let bytes = std::fs::read(job["bodies"].as_str().unwrap()).unwrap();
    let at = bytes.windows(8).rposition(|w| w == b"SCBREP05").unwrap();
    let saved = solidcore_record::native::decode(&bytes[at..]).unwrap();
    let (body, _) = Body::from_record(&saved.solid, true)?;
    let (record, _) = body.to_record()?;
    let picked: Vec<usize> = job["rim"]
        .as_array()
        .unwrap()
        .iter()
        .map(|p| {
            let q = p3(p);
            let mut best = (f64::MAX, 0);
            for (i, e) in record.edges.iter().enumerate() {
                let Ok(c) = crate::eval_curve::ExactCurve::new(e.parameters()) else { continue };
                for k in 0..=2000 {
                    let t = e.interval[0] + (e.interval[1] - e.interval[0]) * k as f64 / 2000.0;
                    let Some(x) = c.point(t) else { continue };
                    let d = (x.x - q[0]).powi(2) + (x.y - q[1]).powi(2) + (x.z - q[2]).powi(2);
                    if d < best.0 {
                        best = (d, i);
                    }
                }
            }
            best.1
        })
        .collect();
    let loops = rim_loops(&record, &picked)?;
    let order = job["order"].as_u64().unwrap() as usize;
    let rim = FillRim {
        body: &body,
        chain: loops.rim,
        holes: loops.holes,
        order,
        orders: Vec::new(),
        pins: Vec::new(),
        marks: Vec::new(),
        classes: Vec::new(),
        spans: job["spans"].as_u64().unwrap() as usize,
        degree: 3,
    };
    let vals = |v: &[P3]| v.iter().map(|p| [p.x, p.y, p.z]).collect::<Vec<_>>();
    if job["mode"] == "layout" {
        let marked = marks::marked(&rim)?;
        let start = start_of(&marked.rim(&rim), None)?;
        let cage = &start.cage;
        let n = cage.points().len();
        let mut nets: Vec<Vec<Vec<[f64; 3]>>> = Vec::new();
        let mut shape = Vec::new();
        for k in (0..n).step_by(3) {
            let pts: Vec<P3> = (0..n)
                .map(|i| P3::new((i == k) as u8 as f64, (i == k + 1) as u8 as f64, (i == k + 2) as u8 as f64))
                .collect();
            let faces = with_points(cage, &pts).sheet_faces().map_err(|e| cage_err(&e))?;
            let mut f = Vec::new();
            for x in &faces {
                let [nu, nv] = x.surface.count();
                f.push((0..nu * nv).map(|q| { let h = x.surface.point(q / nv, q % nv); [h.x, h.y, h.z] }).collect());
                if k == 0 {
                    shape.push(json!({"deg": x.surface.degree(), "knots": x.surface.knots(), "n": [nu, nv], "rect": x.rect}));
                }
            }
            nets.push(f);
        }
        let squares: Vec<Value> = cage.cage_squares().map_err(|e| cage_err(&e))?.iter().map(|s| json!(format!("{s:?}"))).collect();
        let roles: Vec<Value> = start.roles.iter().map(|r| match r {
            Role::Free => json!("free"), Role::Fixed(_) => json!("fixed"), Role::Follows { coef, of, .. } => json!([coef, of]),
        }).collect();
        return Ok(json!({"points": vals(&cage.points()), "frame": cage.frame_vertices(), "roles": roles, "faces": shape, "maps": nets,
            "spans": start.plan.spans, "nb": cage.cage_neighbours(), "nsq": squares.len(), "stars": cage.star_points().len()}));
    }
    let given = job["cage"].as_array().map(|a| {
        a.iter().map(|p| { let q = p3(p); P3::new(q[0], q[1], q[2]) }).collect::<Vec<_>>()
    });
    let join = job["join"].as_bool().unwrap_or(false);
    let made = match &given {
        None => fill_on(&rim, join, None)?,
        Some(p) => {
            let marked = marks::marked(&rim)?;
            let start = start_of(&marked.rim(&rim), None)?;
            fill_on(&rim, join, Some(&with_points(&start.cage, p)))?
        }
    };
    let s = &made.filled.sheet;
    let seams: Vec<Value> = s.seams.iter().map(|x| json!({"gap": x.gap, "ang": x.angle.to_degrees(), "cur": x.curvature,
        "exact": x.exact, "ease_ang": x.ease_angle.to_degrees(), "join": x.join_mismatch, "band": x.band.as_ref().map(|b| b.radius)})).collect();
    let report = made.body.check(crate::CheckLevel::All);
    let faults = format!("{report:?}").chars().take(3000).collect::<String>();
    let valid = report.map(|r| r.is_valid()).unwrap_or(false);
    let mut thick = Vec::new();
    for t in job["thicken"].as_array().unwrap_or(&Vec::new()) {
        let t = t.as_f64().unwrap();
        // the list goes from thick to thin: what holds thick holds thinner
        if thick.iter().any(|x: &Value| x["ok"] == true && x["t"].as_f64().unwrap() * t > 0.0) {
            thick.push(json!({"t": t, "ok": true, "skip": true}));
            continue;
        }
        let b = made.body.copy()?;
        let clock = std::time::Instant::now();
        let r = crate::offset::thicken(&b, t, false);
        let ok = r.is_ok();
        let vol = if ok { b.volume(1e-2).unwrap_or(f64::NAN) } else { f64::NAN };
        thick.push(json!({"t": t, "ok": ok, "vol": vol, "s": clock.elapsed().as_secs_f64(), "err": r.err().map(|e| format!("{e:?}").chars().take(160).collect::<String>())}));
    }
    let faces: Vec<Value> = s.faces.iter().map(|f| net(&f.surface, f.rect)).collect();
    Ok(json!({"cage": vals(&s.cage.points()), "locked": s.locked, "seams": seams, "valid": valid, "faults": faults, "thick": thick, "faces": faces, "closed": made.closed}))
}
