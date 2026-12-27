//! Silicone sleeve mould: a printed plug (the part), a printed sleeve in two halves that holds a
//! poured silicone liner, and a base plate that holds the plug and the sleeve while the silicone
//! is poured.
//!
//! Working frame: the open face (the face the concrete is poured into and trowelled) is the
//! part's lowest face, z = z0, and the silicone stage stands on it. The sleeve's inside is the
//! part's outline seen from above (its convex hull), grown by the silicone thickness and tapered
//! inwards going up at no more than the part's own draft, so the liner is never thinner than
//! asked for and slides out of the sleeve. A lip at the open end locates the liner and keeps
//! concrete from running behind it. The sleeve is open at the top: the silicone is poured in
//! there, level with the sleeve's rim, which leaves the liner's back flat.
//!
//! The sleeve splits on the plane through the part's axis across its narrow sides, with
//! bolting ears along both seams. Round holes across the part get a matching hole through the
//! sleeve, for a steel rod through mould and casting; holes along the part are reported, for a
//! rod pushed in from the open face.

use serde_json::{json, Value};

use crate::boxm::{Bx, ClipSpec, EarSpec};
use crate::cavity::{self, Core};
use crate::build::{between, created, spread};
use crate::geom::{self, grow, hull, inside_depth, simplify, AxisRays, P2, V3};
use crate::{round1, Params, Prep, Runner, HOST_CALLS};

/// A round hole through the part (frame coordinates).
#[derive(Clone, Debug)]
pub struct Hole {
    pub point: V3,
    pub axis: V3,
    pub diameter: f64,
}

/// Where a line across a convex outline (y = v when `along_x`, else x = v) enters and leaves it.
fn cross_section(poly: &[P2], along_x: bool, v: f64) -> (f64, f64) {
    let (i, j) = if along_x { (1, 0) } else { (0, 1) };
    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
    let n = poly.len();
    for k in 0..n {
        let (a, b) = (poly[k], poly[(k + 1) % n]);
        if (a[i] - v) * (b[i] - v) <= 0.0 && (a[i] - b[i]).abs() > 1e-12 {
            let x = a[j] + (v - a[i]) / (b[i] - a[i]) * (b[j] - a[j]);
            lo = lo.min(x);
            hi = hi.max(x);
        }
    }
    (lo, hi)
}

fn area(poly: &[P2]) -> f64 {
    let n = poly.len();
    0.5 * (0..n).map(|i| poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1]).sum::<f64>()
}
fn perimeter(poly: &[P2]) -> f64 {
    let n = poly.len();
    (0..n).map(|i| ((poly[(i + 1) % n][0] - poly[i][0]).powi(2) + (poly[(i + 1) % n][1] - poly[i][1]).powi(2)).sqrt()).sum()
}

/// The part's volume from its mesh (divergence theorem).
fn mesh_volume(m: &geom::Mesh) -> f64 {
    m.tri.iter().map(|t| geom::dot(m.pos[t[0]], geom::cross(m.pos[t[1]], m.pos[t[2]])) / 6.0).sum::<f64>().abs()
}

/// The tangent of the steepest inward taper the sleeve may have: every point of the part at
/// height h must lie at least h·tan inside the outline at the open face.
pub fn taper_tan(m: &geom::Mesh, outline: &[P2], z0: f64) -> f64 {
    let mut t = 5f64.to_radians().tan();
    for p in &m.pos {
        let h = p[2] - z0;
        if h > 2.0 {
            t = t.min(inside_depth(outline, [p[0], p[1]]).max(0.0) / h);
        }
    }
    // A little less than the part has, so the liner keeps its thickness at the top.
    (t.atan() - 0.1f64.to_radians()).max(0.0).tan()
}

/// Round holes in the part, from its cylindrical faces: faces of one axis and radius are taken
/// together; it's a hole when their centre lies on the axis and the axis there is outside the part.
pub fn holes(faces: &Value, rays: &AxisRays, lo: V3, hi: V3) -> Vec<Hole> {
    let small = 0.3 * (hi[0] - lo[0]).min(hi[1] - lo[1]).min(hi[2] - lo[2]);
    let mut groups: Vec<(V3, V3, f64, V3, f64)> = Vec::new(); // origin, axis, radius, area-weighted centroid sum, area
    for f in faces.get("faces").and_then(Value::as_array).cloned().unwrap_or_default() {
        let Some(c) = f.get("cylinder") else { continue };
        let get = |v: Option<&Value>| -> Option<V3> {
            let a = v?.as_array()?;
            Some([a.first()?.as_f64()?, a.get(1)?.as_f64()?, a.get(2)?.as_f64()?])
        };
        let (Some(o), Some(ax), Some(r), Some(ce)) = (get(c.get("origin")), get(c.get("axis")), c.get("radius").and_then(Value::as_f64), get(f.get("centroid"))) else {
            continue;
        };
        if r > small {
            continue;
        }
        let ax = geom::unit(ax);
        let a = f.get("area").and_then(Value::as_f64).unwrap_or(1.0);
        let same = groups.iter_mut().find(|g| {
            let off = geom::sub(o, g.0);
            let along = geom::dot(off, g.1);
            geom::dot(ax, g.1).abs() > 0.999 && (g.2 - r).abs() < 0.01 && geom::norm(geom::sub(off, geom::mul(g.1, along))) < 0.01
        });
        match same {
            Some(g) => {
                g.3 = geom::add(g.3, geom::mul(ce, a));
                g.4 += a;
            }
            None => groups.push((o, ax, r, geom::mul(ce, a), a)),
        }
    }
    let mut out = Vec::new();
    for (o, ax, r, sum, a) in groups {
        let ce = geom::mul(sum, 1.0 / a);
        let foot = geom::add(o, geom::mul(ax, geom::dot(geom::sub(ce, o), ax)));
        if geom::norm(geom::sub(ce, foot)) > 0.5 * r {
            continue; // part of a round, not a whole hole
        }
        if rays.inside(foot) {
            continue; // a boss, not a hole
        }
        // Deep enough to need a rod: a shallow recess is cast as it is.
        let depth = a / (std::f64::consts::TAU * r);
        if depth < (2.0 * r).max(10.0) {
            continue;
        }
        out.push(Hole { point: foot, axis: ax, diameter: 2.0 * r });
    }
    out
}

pub fn build<R: Runner>(r: &mut R, p: &Params, prep: &Prep) -> Result<Value, String> {
    build_with(r, p, prep, true)
}

/// `may_hug`: whether the sleeve may follow the part up its height (it's dropped when the mould
/// would need more commands than one run may make).
fn build_with<R: Runner>(r: &mut R, p: &Params, prep: &Prep, may_hug: bool) -> Result<Value, String> {
    let (lo, hi) = (prep.lo, prep.hi);
    let (z0, z1) = (lo[2], hi[2]);
    // The mesh lies a little inside the part, and outlines are drawn with straight segments: the
    // mould is built for a little more silicone than asked, so the liner is never thinner.
    let t = p.silicone + prep.tol + 0.4;
    let w = p.wall;
    let f = p.flange_thickness / 2.0;
    let fw = p.flange_width;
    let eps = 0.05;
    let bolt_d = crate::bolt_clearance(&p.bolt).unwrap_or(0.0);
    let dowel_d = if p.dowel_diameter > 0.0 { p.dowel_diameter + 0.1 } else { 0.0 };

    // ---------- the sleeve's inside ----------
    r.progress(0.05, "outline and taper");
    let pts: Vec<P2> = prep.mesh.pos.iter().map(|q| [q[0], q[1]]).collect();
    let outline = hull(&pts);
    if outline.len() < 3 {
        return Err("Couldn't read the part's outline.".into());
    }
    let tan_a = taper_tan(&prep.mesh, &outline, z0);
    let taper_deg = tan_a.atan().to_degrees();
    let zc = z1 + t;
    let height = zc - z0;
    // The lip at the open end, and a band round the sleeve's foot thick enough to hold it.
    let (lip, lip_h): (f64, f64) = (4.0, 4.0);
    let band = lip + w.max(3.0);
    // Sketches start 1 mm below the open face, so no face of the cut lies on the sleeve's ends.
    let cav = simplify(&grow(&outline, t + tan_a, 15.0), 0.3);
    let outer_line = simplify(&grow(&outline, t + w, 15.0), 0.3);
    let band_line = simplify(&grow(&outline, t + band, 15.0), 0.3);
    let foot = grow(&outline, t + band.max(w), 8.0);
    let (mut bx0, mut bx1, mut by0, mut by1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for q in &foot {
        bx0 = bx0.min(q[0]);
        bx1 = bx1.max(q[0]);
        by0 = by0.min(q[1]);
        by1 = by1.max(q[1]);
    }
    let (x0, x1, y0, y1) = (bx0, bx1, by0, by1);
    // Split across the narrow sides: the split plane holds the long side.
    let split_y = (x1 - x0) >= (y1 - y0);
    let (xc, yc) = (0.5 * (x0 + x1), 0.5 * (y0 + y1));
    // Where the split plane meets the sleeve's outside at the open face.
    let (s_lo, s_hi) = cross_section(&grow(&outline, t + w, 8.0), split_y, if split_y { yc } else { xc });

    // ---------- hugging the part ----------
    // The sleeve's inside, level by level up the part: the part's outline between neighbouring
    // levels grown by the silicone thickness, never outside the straight tapered inside, and never
    // sloping more than about 42° so the halves still print standing on end. Used when it saves
    // silicone worth having.
    let ctr: P2 = {
        let s = outline.iter().fold([0.0, 0.0], |a, q| [a[0] + q[0], a[1] + q[1]]);
        [s[0] / outline.len() as f64, s[1] / outline.len() as f64]
    };
    // Points at most 6 mm apart round the widest outline, so the straight edges between them cut
    // no corner off.
    let r_far = outline.iter().map(|q| ((q[0] - ctr[0]).powi(2) + (q[1] - ctr[1]).powi(2)).sqrt()).fold(0.0, f64::max) + t;
    let n_pts = ((std::f64::consts::TAU * r_far / 6.0).ceil() as usize).clamp(72, 160);
    let straight_at = |z: f64| grow(&outline, (t + tan_a - (z - z0 + 1.0) * tan_a).max(0.5), 8.0);
    let angles: Vec<f64> = (0..n_pts).map(|i| std::f64::consts::TAU * i as f64 / n_pts as f64).collect();
    let part_h = z1 - z0;
    let nl = ((part_h / 30.0).ceil() as usize).clamp(2, 7);
    let lz: Vec<f64> = (0..=nl).map(|j| z0 + part_h * j as f64 / nl as f64).collect();
    let level_vol = |l: &[(f64, Vec<P2>)]| -> f64 {
        l.windows(2).map(|w| 0.5 * (cavity::area(&w[0].1) + cavity::area(&w[1].1)) * (w[1].0.min(zc) - w[0].0.max(z0)).max(0.0)).sum()
    };
    let mut hug: Option<Vec<(f64, Vec<P2>)>> = None;
    let mut hug_waist = false;
    let mut hug_saves = 0.0;
    'hug: {
        if !may_hug {
            break 'hug;
        }
        let mut rs: Vec<Vec<f64>> = Vec::new();
        for j in 0..=nl {
            let band = cavity::band_hull(&prep.mesh, lz[j.saturating_sub(1)], lz[(j + 1).min(nl)]);
            if band.len() < 3 {
                break 'hug;
            }
            let (grown, st) = (grow(&band, t, 8.0), straight_at(lz[j]));
            let mut r = Vec::new();
            for &a in &angles {
                match (cavity::radial(&grown, ctr, a), cavity::radial(&st, ctr, a)) {
                    (Some(rp), Some(rc)) => r.push(rp.min(rc)),
                    _ => break 'hug,
                }
            }
            rs.push(r);
        }
        let dz = part_h / nl as f64;
        for _ in 0..2 {
            for j in 1..=nl {
                for i in 0..n_pts {
                    rs[j][i] = rs[j][i].max(rs[j - 1][i] - 0.9 * dz);
                }
            }
            for j in (0..nl).rev() {
                for i in 0..n_pts {
                    rs[j][i] = rs[j][i].max(rs[j + 1][i] - 0.9 * dz);
                }
            }
        }
        let poly = |r: &[f64]| -> Vec<P2> { angles.iter().zip(r).map(|(a, r)| [ctr[0] + r * a.cos(), ctr[1] + r * a.sin()]).collect() };
        // From 1 mm below the open face to 1 mm above the sleeve's rim, as the straight inside.
        let mut lv: Vec<(f64, Vec<P2>)> = vec![(z0 - 1.0, poly(&rs[0]))];
        for j in 0..=nl {
            lv.push((lz[j], poly(&rs[j])));
        }
        lv.push((zc + 1.0, poly(&rs[nl])));
        let straight: Vec<(f64, Vec<P2>)> = lv.iter().map(|(z, _)| (*z, straight_at(*z))).collect();
        let saved = level_vol(&straight) - level_vol(&lv);
        hug_saves = saved;
        if saved > 30_000.0 && saved > 0.05 * (level_vol(&straight) - mesh_volume(&prep.mesh)) {
            hug_waist = (0..nl).any(|j| (0..n_pts).any(|i| rs[j + 1][i] > rs[j][i] + 0.5));
            hug = Some(lv);
        }
    }

    // ---------- cavities towards the rim: a printed core on the casting base fills each ----------
    let mut bed_max = [p.bed.x, p.bed.y, p.bed.z];
    bed_max.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let mut cavities = if p.inner_core { cavity::rim_cavities(&prep.mesh, lo, hi, t, zc) } else { Vec::new() };
    for c in &mut cavities {
        if c.core.as_ref().is_some_and(|k| zc + 4.0 - k.tip > bed_max[2]) {
            c.core = None;
            c.why = "the casting base and core would be too tall for the printer".into();
        }
    }
    let cores: Vec<Core> = cavities.iter().filter_map(|c| c.core.clone()).collect();
    let recess_ml = cavity::open_face_recesses(&prep.mesh, lo, hi) / 1000.0;
    let lip_line = match &hug {
        Some(lv) => simplify(&grow(&hull(&lv[0].1), lip + 1.0, 15.0), 0.3),
        None => simplify(&grow(&outline, t + lip + 1.0, 15.0), 0.3),
    };

    // Silicone needed: the tapered inside (Steiner: area of an outline grown by d is A + P d + π d²)
    // and the lip, less the part.
    let (a0, p0) = (area(&outline), perimeter(&outline));
    let n = 200;
    let cav_v: f64 = (0..n)
        .map(|i| {
            let h = (i as f64 + 0.5) * height / n as f64;
            let d = t - h * tan_a;
            (a0 + p0 * d + std::f64::consts::PI * d * d) * height / n as f64
        })
        .sum();
    let ring = |d: f64| a0 + p0 * d + std::f64::consts::PI * d * d;
    let mut lip_v = 0.5 * lip * (ring(t + lip) - ring(t));
    let cav_v = match &hug {
        Some(lv) => {
            let h0 = hull(&lv[0].1);
            lip_v = 0.5 * lip * (cavity::area(&grow(&h0, lip, 15.0)) - cavity::area(&h0));
            level_vol(lv)
        }
        None => cav_v,
    };
    let core_v: f64 = cores.iter().map(|c| c.volume).sum();
    let silicone_ml = (cav_v + lip_v - mesh_volume(&prep.mesh) - core_v) / 1000.0;
    let first_pour_ml: f64 =
        cavities.iter().filter_map(|c| c.core.as_ref().map(|k| c.volume - k.volume_below_rim)).sum::<f64>() / 1000.0;

    // ---------- holes ----------
    let rays = AxisRays::new(&prep.mesh);
    let mut calls = 0;
    calls += 1;
    let faces = r.run("model.faces", json!({"body": prep.part}))?;
    let found = holes(&faces, &rays, lo, hi);
    let across: Vec<Hole> = found.iter().filter(|h| h.axis[2].abs() < 0.1).cloned().collect();
    let along: Vec<Hole> = found.iter().filter(|h| h.axis[2].abs() > 0.99).cloned().collect();
    let slanted = found.len() - across.len() - along.len();

    // Rods along the part that come out of the open face: the base plate gets a socket for each,
    // so the rod stands the plug in place while the silicone is poured.
    let sockets: Vec<&Hole> = along.iter().filter(|h| inside_depth(&outline, [h.point[0], h.point[1]]) > 0.5 * h.diameter).collect();

    // ---------- names ----------
    let existing = &prep.existing;
    let free = |base: &str| -> String {
        let clash = |c: &str| existing.iter().any(|e| e == c || e.starts_with(&format!("{c} (")));
        if !clash(base) {
            return base.to_string();
        }
        (2..).map(|k| format!("{base} #{k}")).find(|c| !clash(c)).unwrap()
    };
    let (n_plug, n_a, n_b, n_base, n_cast) =
        (free("Mould plug"), free("Mould sleeve A"), free("Mould sleeve B"), free("Mould silicone base"), free("Mould casting base"));

    // Seams: up the sleeve's outside where the split plane meets it, leaning in with the taper.
    let seams: Vec<(V3, V3, V3)> = if split_y {
        vec![
            ([s_hi, yc, z0], geom::unit([-tan_a, 0.0, 1.0]), geom::unit([1.0, 0.0, tan_a])),
            ([s_lo, yc, z0], geom::unit([tan_a, 0.0, 1.0]), geom::unit([-1.0, 0.0, tan_a])),
        ]
    } else {
        vec![
            ([xc, s_hi, z0], geom::unit([0.0, -tan_a, 1.0]), geom::unit([0.0, 1.0, tan_a])),
            ([xc, s_lo, z0], geom::unit([0.0, tan_a, 1.0]), geom::unit([0.0, -1.0, tan_a])),
        ]
    };
    let rim_h = 6.0;
    let slant = (1.0 + tan_a * tan_a).sqrt();
    // Ears stop short of both bases' rims.
    let (b0, b1) = ((lip_h + 4.0).max(rim_h + 1.0), (height - rim_h - 1.0) * slant);
    // Wedge clips sit where the bolts would, clear of the 45° ends of the ears.
    let clips = p.clips();
    let clip_w = 16.0;
    let end = if clips { fw + 0.5 * clip_w + 1.0 } else { 15.0 };
    let mut pos = spread(b0 + end, b1 - end, 150.0, 2);
    if pos.is_empty() {
        pos = vec![0.5 * (b0 + b1)];
    }
    let mut row: Vec<(bool, f64)> = if bolt_d > 0.0 || clips { pos.iter().map(|b| (true, *b)).collect() } else { vec![] };
    if dowel_d > 0.0 {
        row.extend(between(&pos).into_iter().take(1).map(|b| (false, b)));
    }
    // Hoops round the outside, clear of the bolt and dowel holes.
    // Pointed hoops: `rib` out from the wall, twice that tall.
    let (rib, rib_h) = (4.0, 9.0);
    let n_hoops = ((height / 70.0).round() as usize).max(2);
    let clear = |z: f64| row.iter().all(|(_, b)| (b / slant - z).abs() > rib_h / 2.0 + 0.5 * bolt_d.max(dowel_d) + 4.0);
    let mut hoops: Vec<f64> = Vec::new();
    for k in 1..=n_hoops {
        let want = (lip_h + 4.0) + (height - lip_h - 4.0 - rib_h) * k as f64 / (n_hoops as f64 + 0.5);
        if let Some(z) = (0..60).map(|i| want + if i % 2 == 0 { 1.0 } else { -1.0 } * (i / 2) as f64).find(|z| clear(*z) && *z > lip_h + 6.0 && *z < height - rim_h - 1.0 - rib_h) {
            hoops.push(z);
        }
    }
    let core_calls: usize = cores.iter().map(|c| 3 * c.levels.len() + 10).sum::<usize>() + if cores.is_empty() { 0 } else { 5 };
    let hug_calls = hug.as_ref().map_or(0, |lv| (2 * lv.len() + 2).saturating_sub(4));
    let planned = prep.calls + calls + 115 + core_calls + hug_calls + if clips { 40 } else { 0 } + 5 * hoops.len() + 2 * (7 + row.len()) + 2 * across.len() + sockets.len() + prep.finish_calls();
    if planned > HOST_CALLS && hug.is_some() {
        r.log("The sleeve follows the outline seen from above only: following the part up its height too would need more commands than one run may make.");
        return build_with(r, p, prep, false);
    }
    if planned > HOST_CALLS {
        let hint = if cores.is_empty() { "" } else { " Set Inner core to Off to build it without the core." };
        return Err(format!("This mould needs about {planned} SolidCraft commands, more than one plugin run may make ({HOST_CALLS}).{hint}"));
    }

    let mut b = Bx { r, calls, k: 0 };

    // ---------- plug ----------
    b.r.progress(0.1, "plug");
    let plug = b.named("solid.move", json!({"bodies": [prep.part], "copy": true, "translate": [0, 0, 0], "body_name": n_plug}))?;

    // ---------- sleeve ----------
    b.r.progress(0.2, "sleeve");
    // A shell following the silicone, `wall` thick, tapered with it.
    let outline_body = |b: &mut Bx<R>, line: &[P2], z: f64, dist: f64, taper: f64, name: &str, exact: bool| -> Result<String, String> {
        b.k += 1;
        let sk = format!("Mould {} outline mm{}", name.to_lowercase(), b.k);
        b.run("sketch.create", json!({"plane": "XY", "offset": z, "name": sk}))?;
        b.run("sketch.line", json!({"points": line, "closed": true}))?;
        b.run("sketch.finish", json!({}))?;
        let args = json!({"sketch": sk, "distance": dist, "taper": taper, "body_name": name});
        if exact { b.named("solid.extrude", args) } else { b.first("solid.extrude", args) }
    };
    // A loft through outlines at heights, each with the same number of points.
    let loft_body = |b: &mut Bx<R>, levels: &[(f64, Vec<P2>)], hole: &[P2], name: &str, exact: bool| -> Result<String, String> {
        let mut secs = Vec::new();
        for (z, line) in levels {
            b.k += 1;
            let sk = format!("Mould {} section mm{}", name.to_lowercase(), b.k);
            b.run("sketch.create", json!({"plane": "XY", "offset": z, "name": sk}))?;
            b.run("sketch.line", json!({"points": line, "closed": true}))?;
            if !hole.is_empty() {
                b.run("sketch.line", json!({"points": hole, "closed": true}))?;
            }
            secs.push(json!({"sketch": sk}));
        }
        // Creating a sketch finishes the one before, so only the last needs finishing.
        b.run("sketch.finish", json!({}))?;
        let args = json!({"sections": secs, "operation": "new", "body_name": name});
        if exact { b.named("solid.loft", args) } else { b.first("solid.loft", args) }
    };
    let sleeve = outline_body(&mut b, &outer_line, z0, height, -taper_deg, &n_a, true)?;
    let mut adds = vec![outline_body(&mut b, &band_line, z0, lip_h + 3.0, 0.0, "Sleeve foot", false)?];
    // The halves print standing on either end, so nothing sticks out flat: the foot band's top
    // edge slopes in at 45°, and the hoops are pointed, 45° above and below.
    let band_top = z0 + lip_h + 3.0;
    b.k += 1;
    let sk_top = format!("Mould sleeve foot top mm{}", b.k);
    b.run("sketch.create", json!({"plane": "XY", "offset": band_top, "name": sk_top}))?;
    b.run("sketch.line", json!({"points": band_line, "closed": true}))?;
    b.run("sketch.finish", json!({}))?;
    adds.push(b.first("solid.extrude", json!({"sketch": sk_top, "distance": band - w + 0.5, "taper": -45.0, "body_name": "Foot slope"}))?);
    for z in &hoops {
        let line = simplify(&grow(&outline, t + w + rib - (z - z0) * tan_a, 15.0), 0.3);
        b.k += 1;
        let sk = format!("Mould hoop outline mm{}", b.k);
        b.run("sketch.create", json!({"plane": "XY", "offset": z, "name": sk}))?;
        b.run("sketch.line", json!({"points": line, "closed": true}))?;
        b.run("sketch.finish", json!({}))?;
        for dir in ["positive", "negative"] {
            adds.push(b.first("solid.extrude", json!({"sketch": sk, "direction": dir, "distance": rib + 0.5, "taper": -45.0, "body_name": "Hoop"}))?);
        }
    }
    b.run("solid.combine", json!({"target": sleeve, "tools": adds, "operation": "join"}))?;
    let space = match &hug {
        Some(lv) => loft_body(&mut b, lv, &[], "Silicone space", false)?,
        None => {
            b.k += 1;
            let sk = format!("Mould silicone outline mm{}", b.k);
            b.run("sketch.create", json!({"plane": "XY", "offset": z0 - 1.0, "name": sk}))?;
            b.run("sketch.line", json!({"points": cav, "closed": true}))?;
            b.run("sketch.finish", json!({}))?;
            b.first("solid.extrude", json!({"sketch": sk, "distance": height + 2.0, "taper": -taper_deg, "body_name": "Silicone space"}))?
        }
    };
    let mut tools = vec![space];
    if lip > 0.0 {
        b.k += 1;
        let sl = format!("Mould silicone lip mm{}", b.k);
        b.run("sketch.create", json!({"plane": "XY", "offset": z0 - 1.0, "name": sl}))?;
        b.run("sketch.line", json!({"points": lip_line, "closed": true}))?;
        b.run("sketch.finish", json!({}))?;
        // A 45° flare rather than a step, so there's no flat ceiling to print over.
        tools.push(b.first("solid.extrude", json!({"sketch": sl, "distance": 1.0 + lip, "taper": -45.0, "body_name": "Silicone lip"}))?);
    }
    // A groove under the foot for the base's sealing ridge: a tongue and groove, with sealant in it.
    let mid = t + lip + 0.5 * (band - lip);
    let groove = outline_body(&mut b, &simplify(&grow(&outline, mid + 0.9, 15.0), 0.3), z0 - 1.0, 2.4, 0.0, "Seal groove", false)?;
    let groove_in = outline_body(&mut b, &simplify(&grow(&outline, mid - 0.9, 15.0), 0.3), z0 - 2.0, 4.4, 0.0, "Seal groove inside", false)?;
    b.combine(&groove, &[groove_in], "cut", false)?;
    tools.push(groove);
    b.combine(&sleeve, &tools, "cut", false)?;
    let plane = if split_y { json!({"origin": [xc, yc, z0], "normal": [0, 1, 0]}) } else { json!({"origin": [xc, yc, z0], "normal": [1, 0, 0]}) };
    // The body keeps the side the normal points to; the new body is the other side.
    let v = b.run("solid.split_body", json!({"body": sleeve, "plane": plane, "body_names": [n_b]}))?;
    let other = created(&v).into_iter().next().ok_or("Couldn't split the sleeve.")?;
    let (pos_half, neg_half) = (sleeve.clone(), other);

    // ---------- rod holes across the part ----------
    let mut rods = Vec::new();
    for h in &across {
        let reach = (x1 - x0).max(y1 - y0) + 2.0 * fw + 20.0;
        let base = geom::sub(h.point, geom::mul(h.axis, reach / 2.0));
        let drill = b.first("solid.cylinder", json!({"diameter": h.diameter + 0.3, "height": reach, "base": base, "axis": h.axis, "body_name": "Rod hole"}))?;
        b.combine(&pos_half, &[drill.clone()], "cut", true)?;
        b.combine(&neg_half, &[drill], "cut", false)?;
        let span = if h.axis[0].abs() > h.axis[1].abs() { x1 - x0 } else { y1 - y0 };
        rods.push(json!({"diameter_mm": round1(h.diameter), "across": true, "length_mm": (span + 40.0).ceil(),
                         "at_mm_from_open_face": round1(h.point[2] - z0)}));
    }
    for h in &along {
        // Through the silicone base, the part, the silicone and the casting base, with 30 mm to grip.
        rods.push(json!({"diameter_mm": round1(h.diameter), "across": false, "length_mm": (height + 4.0 + 30.0).ceil()}));
    }

    // ---------- ears along both seams ----------
    b.r.progress(0.5, "bolting ears");
    let hole = bolt_d.max(dowel_d);
    let root = (0.5 * fw - 0.5 * hole - 1.0).clamp(0.0, 6.0);
    let taper = if clips { 5f64.to_radians().tan() } else { 0.0 };
    let es = EarSpec { f, fw, ov: 1.0_f64.min(w - 0.5), eps, bolt_d, dowel_d, root, pry: 12.0, chamfer: true, taper };
    let travel = 4.0;
    let cs = ClipSpec { width: clip_w, jaw: 3.5, spine: 5.0, seat: root + 0.5 + travel };
    let (mut ears_pos, mut ears_neg) = (Vec::new(), Vec::new());
    let (mut bolts, mut dowels) = (0, 0);
    for (o, e, u) in &seams {
        let (ha, hb, nb, nd) = b.ear(&es, *o, *e, *u, b0, b1, &row)?;
        bolts += nb;
        dowels += nd;
        // `ha` lies on the u × e side.
        let side = geom::cross(*u, *e);
        let a_on_pos = if split_y { side[1] > 0.0 } else { side[0] > 0.0 };
        if a_on_pos {
            ears_pos.extend(ha);
            ears_neg.extend(hb);
        } else {
            ears_neg.extend(ha);
            ears_pos.extend(hb);
        }
    }
    b.combine(&pos_half, &ears_pos, "join", false)?;
    b.combine(&neg_half, &ears_neg, "join", false)?;

    // ---------- base plate ----------
    b.r.progress(0.7, "base plate");
    // A 4 mm plate the shape of the sleeve's foot, with a rim the foot sits in.
    let (g, rw, bt) = (0.3, 3.0, 4.0);
    let base_line = simplify(&grow(&outline, t + band.max(w) + g + rw, 15.0), 0.3);
    let pocket_line = simplify(&grow(&outline, t + band.max(w) + g, 15.0), 0.3);
    let base = outline_body(&mut b, &base_line, z0 - bt, bt + rim_h, 0.0, &n_base, true)?;
    let pocket = outline_body(&mut b, &pocket_line, z0, rim_h + 1.0, 0.0, "Base pocket", false)?;
    b.combine(&base, &[pocket], "cut", false)?;
    // The plug isn't drilled: imported parts can carry gaps SolidCraft's booleans refuse.
    // Sockets go right through, so the rod stands on the bench.
    for h in &sockets {
        let drill = b.first(
            "solid.cylinder",
            json!({"diameter": h.diameter + 0.3, "height": bt + 2.0, "base": [h.point[0], h.point[1], z0 - bt - 1.0], "axis": [0, 0, 1], "body_name": "Rod socket"}),
        )?;
        b.combine(&base, &[drill], "cut", false)?;
    }

    // A sealing ridge in the pocket, under the middle of the sleeve's foot: the foot beds on it in a
    // thin bead of plasticine or sealant, pulled down by the lug bolts.
    let ridge = outline_body(&mut b, &simplify(&grow(&outline, mid + 0.6, 15.0), 0.3), z0 - 0.5, 1.5, 0.0, "Seal ridge", false)?;
    let ridge_in = outline_body(&mut b, &simplify(&grow(&outline, mid - 0.6, 15.0), 0.3), z0 - 1.0, 2.5, 0.0, "Seal ridge inside", false)?;
    b.combine(&ridge, &[ridge_in], "cut", false)?;
    b.run("solid.combine", json!({"target": base, "tools": [ridge], "operation": "join"}))?;

    // ---------- casting base ----------
    // The concrete stage stands on the sleeve's narrow end: a plate as wide as the silicone base,
    // for stability, that backs the silicone and has a rim round the sleeve's top end.
    b.r.progress(0.8, "casting base");
    let top = t + w - height * tan_a;
    let cast = outline_body(&mut b, &base_line, zc, bt, 0.0, &n_cast, true)?;
    let ring = outline_body(&mut b, &simplify(&grow(&outline, top + g + rw, 15.0), 0.3), zc - rim_h, rim_h + 0.5, 0.0, "Casting rim", false)?;
    b.run("solid.combine", json!({"target": cast, "tools": [ring], "operation": "join"}))?;
    let pocket = outline_body(&mut b, &simplify(&grow(&outline, top + g, 15.0), 0.3), zc - rim_h - 1.0, rim_h + 1.0, 0.0, "Casting pocket", false)?;
    // ---------- cores: printed apart, pressed into the casting base, hang into the cavities ----------
    let mut holes_top: Vec<Value> = Vec::new();
    let mut core_names: Vec<String> = Vec::new();
    let mut plate_drills = Vec::new();
    let mut pegs: Vec<(Vec<P2>, P2)> = Vec::new();
    if !cores.is_empty() {
        b.r.progress(0.83, "inner core");
        for (i, c) in cores.iter().enumerate() {
            let name = free(if i == 0 { "Mould core" } else { "Mould core 2" });
            let sq = |side: f64| -> Vec<P2> {
                let h = 0.5 * side;
                vec![[c.centre[0] - h, c.centre[1] - h], [c.centre[0] + h, c.centre[1] - h], [c.centre[0] + h, c.centre[1] + h], [c.centre[0] - h, c.centre[1] + h]]
            };
            // A square hole up the middle: the vent for the air under the tip, and the socket for a
            // square peg on the casting base that locates the core and keeps it from turning.
            let body = loft_body(&mut b, &c.levels, &if c.key > 0.0 { sq(c.key) } else { Vec::new() }, &name, true)?;
            if c.key > 0.0 {
                pegs.push((sq(c.key - 0.4), c.centre));
            } else {
                let vent = b.first(
                    "solid.cylinder",
                    json!({"diameter": 3.0, "height": zc + 1.0 - (c.tip - 1.0), "base": [c.centre[0], c.centre[1], c.tip - 1.0], "axis": [0, 0, 1], "body_name": "Core vent"}),
                )?;
                b.combine(&body, &[vent], "cut", false)?;
            }
            plate_drills.push(b.first("solid.cylinder", json!({"diameter": 3.0, "height": bt + 2.0, "base": [c.centre[0], c.centre[1], zc - 1.0], "axis": [0, 0, 1], "body_name": "Core vent"}))?);
            core_names.push(body);
        }
        // A pour hole over the gap outside the part, square to the split, and vents round it.
        let top_part = cavity::band_hull(&prep.mesh, z1 - 3.0, z1);
        let top_space: Vec<P2> = match &hug {
            Some(lv) => lv.last().unwrap().1.clone(),
            None => straight_at(zc),
        };
        let pour_a = if split_y { 0.5 } else { 0.0 } * std::f64::consts::PI;
        for (k, d) in [(0, 8.0), (1, 3.0), (2, 3.0), (3, 3.0)] {
            let a = pour_a + 0.5 * std::f64::consts::PI * (if k == 0 { 0.0 } else { [2.0, 1.0, 3.0][k - 1] });
            let (Some(rp), Some(rc)) = (cavity::radial(&top_part, ctr, a), cavity::radial(&top_space, ctr, a)) else { continue };
            let r_ = 0.5 * (rp + rc);
            let at = [ctr[0] + r_ * a.cos(), ctr[1] + r_ * a.sin()];
            plate_drills.push(b.first("solid.cylinder", json!({"diameter": d, "height": bt + 1.5, "base": [at[0], at[1], zc - 0.5], "axis": [0, 0, 1], "body_name": "Pour hole"}))?);
            holes_top.push(json!({"kind": if k == 0 { "pour" } else { "vent" }, "diameter_mm": d}));
        }
    }

    plate_drills.insert(0, pocket);
    b.combine(&cast, &plate_drills, "cut", false)?;
    // The pegs, 10 mm into the cores, with the vent through them.
    let mut peg_bodies = Vec::new();
    for (sqr, at) in &pegs {
        b.k += 1;
        let sk = format!("Mould core peg mm{}", b.k);
        b.run("sketch.create", json!({"plane": "XY", "offset": zc + 0.5, "name": sk}))?;
        b.run("sketch.line", json!({"points": sqr, "closed": true}))?;
        let vent: Vec<P2> = (0..12).map(|i| {
            let a = std::f64::consts::TAU * i as f64 / 12.0;
            [at[0] + 1.6 * a.cos(), at[1] + 1.6 * a.sin()]
        }).collect();
        b.run("sketch.line", json!({"points": vent, "closed": true}))?;
        b.run("sketch.finish", json!({}))?;
        peg_bodies.push(b.first("solid.extrude", json!({"sketch": sk, "direction": "negative", "distance": 10.5, "body_name": "Core peg"}))?);
    }
    if !peg_bodies.is_empty() {
        b.run("solid.combine", json!({"target": cast, "tools": peg_bodies, "operation": "join"}))?;
    }
    for h in &sockets {
        let drill = b.first(
            "solid.cylinder",
            json!({"diameter": h.diameter + 0.3, "height": bt + 2.0, "base": [h.point[0], h.point[1], zc - 1.0], "axis": [0, 0, 1], "body_name": "Rod socket"}),
        )?;
        b.combine(&cast, &[drill], "cut", false)?;
    }

    // ---------- lugs: a tab on each base beside each ear, held by the ear's end bolt ----------
    let bolt_bs: Vec<f64> = row.iter().filter(|(is_bolt, _)| *is_bolt).map(|(_, b)| *b).collect();
    let lug_t = 5.0;
    let mut lug_bolts = 0;
    if let (Some(&lo_b), Some(&hi_b)) = (bolt_bs.first(), bolt_bs.last()) {
        b.r.progress(0.85, "lugs");
        let a_lo = root + 0.3;
        let (c0, c1) = (f + 0.2, f + 0.2 + lug_t);
        let reach = if clips { 0.5 * clip_w + 2.0 } else { 0.5 * bolt_d + 6.0 };
        // A 45° gusset on the lug's outer face, standing on the print bed (each base prints plate
        // down), against the bolt pulling the lug towards the ear.
        // 10 mm out from the lug, up 60% of its height.
        let (gus_c, gus_b) = (10.0, (0.6 * (lo_b + reach + bt)).clamp(6.0, 30.0));
        for (target, b_lo, b_hi, at, foot, up) in [
            (&base, -bt + 0.5, lo_b + reach, lo_b, -bt + 0.5, 1.0),
            (&cast, hi_b - reach, height * slant + bt - 0.5, hi_b, height * slant + bt - 0.5, -1.0),
        ] {
            let mut tabs = Vec::new();
            for (o, e, u) in &seams {
                let tab = if clips {
                    // Lying on the ear's sloped face, with the same slope outside for the clip.
                    let lug = vec![[a_lo, es.face(a_lo) + 0.2], [fw, es.face(fw) + 0.2], [fw, es.face(fw) + 0.2 + lug_t], [a_lo, es.face(a_lo) + 0.2 + lug_t]];
                    b.profile_body(&lug, b_lo, b_hi - b_lo, "Lug")?
                } else {
                    let tab = b.first("solid.box", json!({"corner": [a_lo, b_lo, c0], "length": fw - a_lo, "width": b_hi - b_lo, "height": c1 - c0, "body_name": "Lug"}))?;
                    let drill = b.first("solid.cylinder", json!({"diameter": bolt_d, "height": c1 - c0 + 2.0, "base": [0.5 * fw, at, c0 - 1.0], "axis": [0, 0, 1], "body_name": "Lug hole"}))?;
                    b.combine(&tab, &[drill], "cut", false)?;
                    tab
                };
                let n = geom::cross(*u, *e);
                let rot = geom::Rot::from_columns(*u, *e, n);
                let mut mv = json!({"bodies": [tab], "translate": o});
                if !rot.is_none() {
                    mv["axis"] = json!(rot.axis);
                    mv["angle"] = json!(format!("{} deg", rot.deg));
                    mv["origin"] = json!([0, 0, 0]);
                }
                b.run("solid.move", mv)?;
                tabs.push(tab);
                lug_bolts += 1;
                // The gusset: a triangle in the lug's (c, b) plane, run out along u.
                let at_w = |a: f64, bb: f64, c: f64| geom::add(*o, geom::add(geom::mul(*u, a), geom::add(geom::mul(*e, bb), geom::mul(n, c))));
                b.k += 1;
                let sk = format!("Mould lug gusset mm{}", b.k);
                b.run("sketch.create", json!({"plane": {"origin": at_w(a_lo, 0.0, 0.0), "x_dir": n, "y_dir": e}, "name": sk}))?;
                b.run("sketch.line", json!({"points": [[c1 - 0.5, foot], [c1 + gus_c, foot], [c1 - 0.5, foot + up * gus_b]], "closed": true}))?;
                b.run("sketch.finish", json!({}))?;
                // The sketch's normal is x × y = n × e = -u, so the gusset grows the other way.
                tabs.push(b.first("solid.extrude", json!({"sketch": sk, "direction": "negative", "distance": fw - a_lo, "body_name": "Lug gusset"}))?);
            }
            b.run("solid.combine", json!({"target": target, "tools": tabs, "operation": "join"}))?;
        }
    }
    // ---------- clips: one of each kind, made in place; the report says how many to print ----------
    let mut clip_bodies: Vec<String> = Vec::new();
    let (mut lug_clips, mut ear_clips) = (0usize, 0usize);
    if clips {
        let fasteners: Vec<f64> = row.iter().filter(|(c, _)| *c).map(|(_, b)| *b).collect();
        let lug_at: Vec<f64> = match (fasteners.first(), fasteners.last()) {
            (Some(&lo), Some(&hi)) if hi > lo => vec![lo, hi],
            (Some(&lo), _) => vec![lo],
            _ => vec![],
        };
        lug_clips = lug_at.len() * seams.len();
        ear_clips = fasteners.iter().filter(|b| !lug_at.contains(b)).count() * seams.len();
        let (o, e, u) = seams[0];
        if let Some(&at) = lug_at.first() {
            clip_bodies.push(b.clip(&es, &cs, o, e, u, at, 0.2 + lug_t, &free("Mould lug clip"))?);
        }
        if let Some(&at) = fasteners.iter().find(|b| !lug_at.contains(b)) {
            clip_bodies.push(b.clip(&es, &cs, o, e, u, at, 0.0, &free("Mould clip"))?);
        }
    }
    // Bolt lengths: what they clamp, plus two washers and a nut, up to a stock length.
    let stock = |grip: f64| -> f64 {
        let need = grip + 2.0 + 0.8 * bolt_d + 2.0;
        [12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 60.0].into_iter().find(|l| *l >= need).unwrap_or(need.ceil())
    };

    // ---------- does every piece fit the printer? ----------
    let mut all = vec![plug.clone(), pos_half.clone(), neg_half.clone(), base.clone(), cast.clone()];
    all.extend(core_names.iter().cloned());
    all.extend(clip_bodies.iter().cloned());
    let m = b.run("inspect.measure", json!({"bodies": all}))?;
    let mut bed = [p.bed.x, p.bed.y, p.bed.z];
    bed.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let mut sizes = Vec::new();
    let (mut mould_g, mut plug_g) = (0.0, 0.0);
    for body in m.get("bodies").and_then(Value::as_array).cloned().unwrap_or_default() {
        let name = body.get("name").and_then(Value::as_str).unwrap_or("").to_string();
        let bb = body.get("bbox");
        let get = |k: &str, i: usize| bb.and_then(|x| x.get(k)).and_then(|x| x.get(i)).and_then(Value::as_f64).unwrap_or(0.0);
        let mut d: Vec<f64> = (0..3).map(|i| get("max", i) - get("min", i)).collect();
        let shown = d.iter().map(|x| format!("{:.0}", x)).collect::<Vec<_>>().join(" × ");
        d.sort_by(|a, b| a.partial_cmp(b).unwrap());
        if d.iter().zip(&bed).any(|(x, y)| *x > *y + 0.01) {
            return Err(format!(
                "\"{name}\" would be {shown} mm, too big for your printer ({:.0} × {:.0} × {:.0} mm) in any direction. Choose a bigger \
                 printer (Custom), or a thinner Wall or Silicone thickness.",
                p.bed.x, p.bed.y, p.bed.z
            ));
        }
        // Filament, roughly: 1.2 mm of walls and skins over the whole surface, 15% infill inside.
        let vol = body.get("volume_mm3").and_then(Value::as_f64).unwrap_or(0.0);
        let skin = body.get("area_mm2").and_then(Value::as_f64).unwrap_or(0.0) * 1.2;
        let grams = (vol.min(skin) + 0.15 * (vol - skin).max(0.0)) / 1000.0 * 1.24;
        if name != plug {
            mould_g += grams;
        } else {
            plug_g = grams;
        }
        sizes.push(json!({"piece": name, "size_mm": d.iter().map(|x| round1(*x)).collect::<Vec<_>>(), "pla_g": grams.round()}));
    }
    let calls = b.calls;
    prep.finish(r, &all)?;

    let mut warnings = Vec::new();
    if taper_deg < 0.5 && hug.is_none() {
        warnings.push(format!(
            "The part has almost no draft ({taper_deg:.1}°), so the sleeve's inside is nearly straight: the liner will be stiff to pull out \
             of the sleeve. Split the halves first, then peel."
        ));
    }
    if hug_waist {
        warnings.push("The part is narrower lower down, and the sleeve follows it: open the sleeve halves to take the plug out, then close them again before the concrete.".into());
    }
    if recess_ml > 20.0 {
        warnings.push(format!(
            "The part has a recess of about {recess_ml:.0} mL in the open face: it stands on the silicone base, so silicone can't reach it and it would cast \
             solid. Choose the opposite face as the open face, and the casting base's core fills it."
        ));
    }
    if slanted > 0 {
        warnings.push(format!("{slanted} slanted hole(s) got no rod hole in the sleeve: drill them in the casting afterwards."));
    }
    if sockets.is_empty() && across.is_empty() {
        warnings.push("The part has no holes to locate the plug with rods: centre it on the base plate by eye, using the sleeve to check the gap all round, and glue it down.".into());
    }
    for w_ in &warnings {
        r.log(w_);
    }
    Ok(json!({
        "part": prep.source,
        "plug": plug,
        "sleeve": [pos_half, neg_half],
        "silicone_base": base,
        "casting_base": cast,
        "pieces": all.len(),
        "clips": if clips { json!({"bodies": clip_bodies, "lug_clips_to_print": lug_clips, "ear_clips_to_print": ear_clips,
                                   "note": "tap each clip towards the wall until tight; PETG holds best"}) } else { Value::Null },
        "silicone": {"thickness_mm": p.silicone, "volume_ml": silicone_ml.round(), "mass_g_at_sg_1_05": (silicone_ml * 1.05).round(),
                     "pour_to_mm_above_open_face": round1(height)},
        "taper_deg": (taper_deg * 100.0).round() / 100.0,
        "sleeve_follows_part": hug.is_some(),
        "following_saves_ml": (hug_saves / 1000.0).round(),
        "cavities": cavities.iter().map(|c| json!({"volume_ml": (c.volume / 1000.0).round(), "core": c.core.is_some(),
            "core_volume_ml": c.core.as_ref().map(|k| (k.volume / 1000.0).round()), "why_not": if c.core.is_some() { Value::Null } else { json!(c.why) }})).collect::<Vec<_>>(),
        "core": if cores.is_empty() { Value::Null } else { json!({
            "bodies": core_names,
            "pour_first_into_cavity_ml": (first_pour_ml / 10.0).ceil() * 10.0,
            "holes": holes_top,
            "note": "Push the core onto the casting base's square peg (a drop of glue holds it while you fit it). The casting base goes on before the silicone: pour the first amount into the cavity, lower the casting base and core in and fasten it, then pour the rest through the pour hole until silicone shows at the vents."})},
        "split": if split_y { "across Y" } else { "across X" },
        "rods": rods,
        "bolts": if clips { Value::Null } else { json!({"size": p.bolt, "ear_bolts": bolts.saturating_sub(lug_bolts), "ear_bolt_length_mm": stock(2.0 * f),
                  "lug_bolts": lug_bolts, "lug_bolt_length_mm": stock(2.0 * f + 0.2 + lug_t)}) },
        "dowel_holes": {"diameter_mm": p.dowel_diameter, "count": dowels},
        "base_rod_sockets": sockets.len(),
        "sizes": sizes,
        "pla_g": {"sleeve_and_base": mould_g.round(), "plug": plug_g.round(), "note": "estimate at 3 walls and 15% infill"},
        "turned": prep.turn.is_some(),
        "host_calls": calls + prep.calls + prep.finish_calls(),
        "warnings": warnings,
    }))
}
