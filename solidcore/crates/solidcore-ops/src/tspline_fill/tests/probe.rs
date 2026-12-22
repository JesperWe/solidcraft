use super::*;
#[test]
fn p2() {
    crate::test_corpus::rig_fixes();
    let rs: Vec<f64> = std::env::var("R")
        .unwrap_or("1,2,3,5,7,8,10,13,16,20,30,50,64,100,500".into())
        .split(',')
        .map(|x| x.parse().unwrap())
        .collect();
    for radius in rs {
        let run = std::panic::catch_unwind(|| {
            let (sheet, chain) = cornered_window(radius);
            let r = FillRim {
                order: 1,
                spans: 3,
                ..rim(&sheet, &chain)
            };
            let made = fill(&r, true).map_err(|e| format!("fill {e}"))?;
            let cage = &made.filled.sheet.cage;
            let sides: Vec<(usize, Side, usize)> = made
                .filled
                .start
                .sides
                .iter()
                .map(|s| (s.chart, s.side, s.order))
                .collect();
            let mut out = Vec::new();
            for (what, at) in cage.cage_squares().unwrap().iter().map(|s| (s.chart, s.at)) {
                for cut in [RowCut::Lengthwise, RowCut::Crosswise] {
                    let (s, _) = cage
                        .split_squares_in_two(&[(what, at)], cut)
                        .map_err(|e| format!("split {e}"))?;
                    let (edited, _) = s
                        .attach_rule_report(&sides)
                        .map_err(|e| format!("rule {e}"))?;
                    match fill_on(&r, true, Some(&edited)) {
                        Ok(_) => out.push("ok".to_string()),
                        Err(e) => out.push(format!("{at:?} {cut:?} {e}")),
                    }
                }
            }
            Ok::<_, String>(out)
        });
        match run {
            Ok(Ok(o)) => println!(
                "P2 r{radius} {} of {} first bad {:?}",
                o.iter().filter(|x| *x == "ok").count(),
                o.len(),
                o.iter().find(|x| *x != "ok")
            ),
            x => println!("P2 r{radius} {x:?}"),
        }
    }
}
