//! Shapes the silicone mould follows, from the part's mesh: cavities that open towards the
//! sleeve's rim (filled with a printed core on the casting base, so the silicone there is only a
//! liner), recesses in the open face (which no open mould can fill), and slices of the part up
//! its height (so the sleeve's inside can hug the part rather than its outline seen from above).
//!
//! Working frame as in `silicone`: the open face is the part's lowest face, z0; the rim end is z1.

use crate::geom::{hull, Mesh, P2, V3};

/// The highest (or lowest) surface of the part over a grid of points seen from above (below).
pub struct HeightMap {
    pub x0: f64,
    pub y0: f64,
    pub dx: f64,
    pub nx: usize,
    pub ny: usize,
    /// NaN where nothing of the part lies over the point.
    pub h: Vec<f64>,
}

impl HeightMap {
    pub fn new(m: &Mesh, lo: V3, hi: V3, dx: f64, from_top: bool) -> HeightMap {
        let (x0, y0) = (lo[0] - 2.0 * dx, lo[1] - 2.0 * dx);
        let nx = ((hi[0] - x0) / dx).ceil() as usize + 3;
        let ny = ((hi[1] - y0) / dx).ceil() as usize + 3;
        let mut h = vec![f64::NAN; nx * ny];
        for t in &m.tri {
            let [a, b, c] = [m.pos[t[0]], m.pos[t[1]], m.pos[t[2]]];
            let det = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
            if det.abs() < 1e-9 {
                continue; // edge-on from above
            }
            let fx = |x: f64| ((x - x0) / dx - 0.5).max(0.0);
            let fy = |y: f64| ((y - y0) / dx - 0.5).max(0.0);
            let (i0, i1) = (fx(a[0].min(b[0]).min(c[0])).floor() as usize, (fx(a[0].max(b[0]).max(c[0])).ceil() as usize).min(nx - 1));
            let (j0, j1) = (fy(a[1].min(b[1]).min(c[1])).floor() as usize, (fy(a[1].max(b[1]).max(c[1])).ceil() as usize).min(ny - 1));
            for j in j0..=j1 {
                let py = y0 + (j as f64 + 0.5) * dx;
                for i in i0..=i1 {
                    let px = x0 + (i as f64 + 0.5) * dx;
                    let u = ((px - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (py - a[1])) / det;
                    let v = ((b[0] - a[0]) * (py - a[1]) - (px - a[0]) * (b[1] - a[1])) / det;
                    if u < -1e-9 || v < -1e-9 || u + v > 1.0 + 1e-9 {
                        continue;
                    }
                    let z = a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2]);
                    let k = j * nx + i;
                    let old = h[k];
                    if old.is_nan() || (from_top && z > old) || (!from_top && z < old) {
                        h[k] = z;
                    }
                }
            }
        }
        HeightMap { x0, y0, dx, nx, ny, h }
    }

    fn centre(&self, k: usize) -> P2 {
        [self.x0 + ((k % self.nx) as f64 + 0.5) * self.dx, self.y0 + ((k / self.nx) as f64 + 0.5) * self.dx]
    }

    fn cell(&self, p: P2) -> Option<usize> {
        let (i, j) = ((p[0] - self.x0) / self.dx, (p[1] - self.y0) / self.dx);
        (i >= 0.0 && j >= 0.0 && (i as usize) < self.nx && (j as usize) < self.ny).then(|| j as usize * self.nx + i as usize)
    }

    /// Groups of `deep` cells that can't be reached from the grid's edge through deep cells: the
    /// part closes them in all round.
    fn enclosed(&self, deep: &[bool]) -> Vec<Vec<usize>> {
        let (nx, ny) = (self.nx, self.ny);
        let mut seen = vec![false; nx * ny];
        let nbrs = |k: usize| {
            let (i, j) = (k % nx, k / nx);
            let mut v = Vec::with_capacity(4);
            if i > 0 {
                v.push(k - 1);
            }
            if i + 1 < nx {
                v.push(k + 1);
            }
            if j > 0 {
                v.push(k - nx);
            }
            if j + 1 < ny {
                v.push(k + nx);
            }
            v
        };
        let mut stack: Vec<usize> = (0..nx * ny).filter(|&k| deep[k] && (k % nx == 0 || k % nx == nx - 1 || k / nx == 0 || k / nx == ny - 1)).collect();
        for &k in &stack {
            seen[k] = true;
        }
        while let Some(k) = stack.pop() {
            for n in nbrs(k) {
                if deep[n] && !seen[n] {
                    seen[n] = true;
                    stack.push(n);
                }
            }
        }
        let mut groups = Vec::new();
        for s in 0..nx * ny {
            if !deep[s] || seen[s] {
                continue;
            }
            seen[s] = true;
            let (mut g, mut st) = (vec![s], vec![s]);
            while let Some(k) = st.pop() {
                for n in nbrs(k) {
                    if deep[n] && !seen[n] {
                        seen[n] = true;
                        g.push(n);
                        st.push(n);
                    }
                }
            }
            groups.push(g);
        }
        groups
    }
}

/// A printed core hanging from the casting base into a cavity.
#[derive(Clone, Debug)]
pub struct Core {
    /// Outlines from the top (against the casting base's plate) down to the tip, each with the
    /// same number of points, for a loft.
    pub levels: Vec<(f64, Vec<P2>)>,
    pub centre: P2,
    pub tip: f64,
    /// mm³ below the casting base's plate, and below the part's rim.
    pub volume: f64,
    pub volume_below_rim: f64,
    /// Side of a square hole up the core's middle (its vent, and the socket for the casting base's
    /// peg); 0 when the tip is too small for one.
    pub key: f64,
}

#[derive(Clone, Debug)]
pub struct Cavity {
    /// mm³ of the cavity below the part's rim.
    pub volume: f64,
    pub core: Option<Core>,
    /// Why no core, when there's none.
    pub why: String,
}

pub const STAR_POINTS: usize = 36;

/// Area of a polygon (absolute).
pub fn area(poly: &[P2]) -> f64 {
    let n = poly.len();
    (0.5 * (0..n).map(|i| poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1]).sum::<f64>()).abs()
}

/// Cavities that open towards the rim end (z1), each with a core when one is worth printing:
/// the core keeps `t` of silicone from the part everywhere and pulls straight up out of the liner.
/// `zc` is the underside of the casting base's plate.
pub fn rim_cavities(m: &Mesh, lo: V3, hi: V3, t: f64, zc: f64) -> Vec<Cavity> {
    let (z0, z1) = (lo[2], hi[2]);
    let dx = ((hi[0] - lo[0]).max(hi[1] - lo[1]) / 140.0).max(1.0);
    let map = HeightMap::new(m, lo, hi, dx, true);
    let n = map.nx * map.ny;
    let deep: Vec<bool> = map.h.iter().map(|h| h.is_nan() || *h < z1 - t).collect();
    let mut out = Vec::new();
    for g in map.enclosed(&deep) {
        let hz = |k: usize| if map.h[k].is_nan() { z0 } else { map.h[k] };
        let volume: f64 = g.iter().map(|&k| (z1 - hz(k)) * dx * dx).sum();
        if volume < 20_000.0 {
            continue; // a dimple, not a cavity
        }
        let mut member = vec![false; n];
        for &k in &g {
            member[k] = true;
        }
        // The lowest the core may reach over each cell: `te` clear of every point of the part
        // under the open sky (a little more than t, for the grid).
        let te = t + 0.75 * dx;
        let reach = (te / dx).ceil() as i64;
        let mut low = vec![f64::INFINITY; n];
        for &k in &g {
            let (i, j) = ((k % map.nx) as i64, (k / map.nx) as i64);
            let mut z = f64::MIN;
            for dj in -reach..=reach {
                for di in -reach..=reach {
                    let d = dx * ((di * di + dj * dj) as f64).sqrt();
                    if d > te {
                        continue;
                    }
                    let (a, b) = (i + di, j + dj);
                    let hn = if a < 0 || b < 0 || a >= map.nx as i64 || b >= map.ny as i64 {
                        f64::INFINITY
                    } else {
                        let kk = b as usize * map.nx + a as usize;
                        if map.h[kk].is_nan() {
                            if member[kk] { z0 } else { f64::INFINITY }
                        } else {
                            map.h[kk]
                        }
                    };
                    z = z.max(hn + (te * te - d * d).sqrt());
                }
            }
            low[k] = z;
        }
        let at_rim = g.iter().filter(|&&k| low[k] <= z1).count();
        if at_rim == 0 {
            out.push(Cavity { volume, core: None, why: "too narrow for a core".into() });
            continue;
        }
        // The tip: where the core's section is still 15% of its section at the rim, so it doesn't
        // end in a spike.
        let mut lows: Vec<f64> = g.iter().map(|&k| low[k]).filter(|z| *z <= z1).collect();
        lows.sort_by(|a, b| a.partial_cmp(b).unwrap());
        // (A hair above, so a flat floor's cells, equal but for rounding, all count.)
        let tip = lows[((0.15 * at_rim as f64).ceil() as usize).min(lows.len() - 1)] + 1e-6;
        if z1 - tip < (2.0 * t).max(20.0) {
            out.push(Cavity { volume, core: None, why: "too shallow for a core".into() });
            continue;
        }
        // Rays from a point inside the tip's section reach every section: they're nested.
        let tip_cells: Vec<usize> = g.iter().copied().filter(|&k| low[k] <= tip).collect();
        let mean = tip_cells.iter().fold([0.0, 0.0], |s, &k| {
            let c = map.centre(k);
            [s[0] + c[0], s[1] + c[1]]
        });
        let mean = [mean[0] / tip_cells.len() as f64, mean[1] / tip_cells.len() as f64];
        let centre = if map.cell(mean).is_some_and(|k| low[k] <= tip) {
            mean
        } else {
            let k = *tip_cells
                .iter()
                .min_by(|a, b| {
                    let (ca, cb) = (map.centre(**a), map.centre(**b));
                    let d = |c: P2| (c[0] - mean[0]).powi(2) + (c[1] - mean[1]).powi(2);
                    d(ca).partial_cmp(&d(cb)).unwrap()
                })
                .unwrap();
            map.centre(k)
        };
        let star = |z: f64| -> Vec<P2> {
            (0..STAR_POINTS)
                .map(|i| {
                    let a = std::f64::consts::TAU * i as f64 / STAR_POINTS as f64;
                    let (c, s) = (a.cos(), a.sin());
                    let step = dx / 3.0;
                    let mut r = 0.0;
                    while map.cell([centre[0] + (r + step) * c, centre[1] + (r + step) * s]).is_some_and(|k| low[k] <= z) {
                        r += step;
                    }
                    let r = (r - 0.5 * dx).max(0.5);
                    [centre[0] + r * c, centre[1] + r * s]
                })
                .collect()
        };
        // Levels: the casting base's underside, the rim, then evenly down to the tip. Each outline is the
        // section allowed at the next level down, so the loft between two levels never comes
        // closer to the part than t.
        let bands = (((z1 - tip) / 35.0).ceil() as usize).clamp(1, 5);
        let mut zs = vec![zc, z1];
        zs.extend((1..=bands).map(|k| z1 - (z1 - tip) * k as f64 / bands as f64));
        let levels: Vec<(f64, Vec<P2>)> = (0..zs.len()).map(|j| (zs[j], star(zs[(j + 1).min(zs.len() - 1)]))).collect();
        let (mut volume_core, mut below) = (0.0, 0.0);
        for w in levels.windows(2) {
            let (za, zb) = (w[0].0.min(zc), w[1].0);
            let v = 0.5 * (area(&w[0].1) + area(&w[1].1)) * (za - zb).max(0.0);
            volume_core += v;
            if zb < z1 {
                below += 0.5 * (area(&w[0].1) + area(&w[1].1)) * (za.min(z1) - zb).max(0.0);
            }
        }
        if volume_core < 50_000.0 {
            out.push(Cavity { volume, core: None, why: "a core would save less than 50 mL".into() });
            continue;
        }
        let r_tip = levels.last().unwrap().1.iter().map(|p| ((p[0] - centre[0]).powi(2) + (p[1] - centre[1]).powi(2)).sqrt()).fold(f64::MAX, f64::min);
        let key = (1.2 * r_tip).min(10.0);
        let key = if key >= 5.0 { key } else { 0.0 };
        out.push(Cavity { volume, core: Some(Core { levels, centre, tip, volume: volume_core, volume_below_rim: below, key }), why: String::new() });
    }
    out
}

/// mm³ of recesses in the open face that the part closes in all round: the open mould can't fill
/// them, so they cast solid.
pub fn open_face_recesses(m: &Mesh, lo: V3, hi: V3) -> f64 {
    let z0 = lo[2];
    let dx = ((hi[0] - lo[0]).max(hi[1] - lo[1]) / 140.0).max(1.0);
    let map = HeightMap::new(m, lo, hi, dx, false);
    let deep: Vec<bool> = map.h.iter().map(|h| h.is_nan() || *h > z0 + 5.0).collect();
    map.enclosed(&deep).iter().map(|g| g.iter().filter(|&&k| !map.h[k].is_nan()).map(|&k| (map.h[k] - z0) * dx * dx).sum::<f64>()).filter(|v| *v > 20_000.0).sum()
}

/// The part's outline seen from above between two heights: the convex hull of its points there,
/// with the sections at both heights.
pub fn band_hull(m: &Mesh, za: f64, zb: f64) -> Vec<P2> {
    let mut pts: Vec<P2> = m.pos.iter().filter(|p| p[2] >= za && p[2] <= zb).map(|p| [p[0], p[1]]).collect();
    for t in &m.tri {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            let (p, q) = (m.pos[a], m.pos[b]);
            for z in [za, zb] {
                if (p[2] - z) * (q[2] - z) < 0.0 {
                    let s = (z - p[2]) / (q[2] - p[2]);
                    pts.push([p[0] + s * (q[0] - p[0]), p[1] + s * (q[1] - p[1])]);
                }
            }
        }
    }
    hull(&pts)
}

/// Distance from `c` along direction `a` (radians) to the edge of a convex polygon around it.
pub fn radial(poly: &[P2], c: P2, a: f64) -> Option<f64> {
    let d = [a.cos(), a.sin()];
    let n = poly.len();
    let mut best: Option<f64> = None;
    for i in 0..n {
        let (p, q) = (poly[i], poly[(i + 1) % n]);
        let e = [q[0] - p[0], q[1] - p[1]];
        let den = d[0] * e[1] - d[1] * e[0];
        if den.abs() < 1e-12 {
            continue;
        }
        let w = [p[0] - c[0], p[1] - c[1]];
        let s = (w[0] * e[1] - w[1] * e[0]) / den;
        let u = (w[0] * d[1] - w[1] * d[0]) / den;
        if s > 0.0 && (-1e-9..=1.0 + 1e-9).contains(&u) {
            best = Some(best.map_or(s, |b: f64| b.max(s)));
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A closed mesh of a cup: outer radius ro, inner ri, height h, floor f.
    fn cup(ro: f64, ri: f64, h: f64, f: f64) -> Mesh {
        let n = 48;
        let mut pos = Vec::new();
        let ring = |r: f64, z: f64, pos: &mut Vec<V3>| {
            for i in 0..n {
                let a = std::f64::consts::TAU * i as f64 / n as f64;
                pos.push([r * a.cos(), r * a.sin(), z]);
            }
        };
        ring(ro, 0.0, &mut pos);
        ring(ro, h, &mut pos);
        ring(ri, h, &mut pos);
        ring(ri, f, &mut pos);
        pos.push([0.0, 0.0, 0.0]);
        pos.push([0.0, 0.0, f]);
        let mut tri = Vec::new();
        for r in 0..3 {
            for i in 0..n {
                let (a, b) = (r * n + i, r * n + (i + 1) % n);
                let (c, d) = (a + n, b + n);
                tri.push([a, b, d]);
                tri.push([a, d, c]);
            }
        }
        for i in 0..n {
            tri.push([4 * n, (i + 1) % n, i]);
            tri.push([4 * n + 1, 3 * n + i, 3 * n + (i + 1) % n]);
        }
        Mesh { pos, tri }
    }

    #[test]
    fn finds_a_cup_cavity_and_keeps_the_core_clear() {
        let m = cup(60.0, 48.0, 220.0, 18.0);
        let (lo, hi) = ([-60.0, -60.0, 0.0], [60.0, 60.0, 220.0]);
        let cav = rim_cavities(&m, lo, hi, 10.0, 230.0);
        assert_eq!(cav.len(), 1, "{cav:?}");
        let core = cav[0].core.as_ref().expect("a core");
        // Cavity about π 48² 202 = 1.46 L.
        assert!((cav[0].volume / 1.46e6 - 1.0).abs() < 0.08, "{}", cav[0].volume);
        // The tip stays 10 mm off the floor; the sides 10 mm off the wall.
        assert!(core.tip >= 28.0 && core.tip < 33.0, "{}", core.tip);
        for (_, l) in &core.levels {
            for p in l {
                assert!((p[0] * p[0] + p[1] * p[1]).sqrt() <= 38.0 + 1e-6);
            }
        }
        assert!(open_face_recesses(&m, lo, hi) == 0.0);
    }

    #[test]
    fn a_cup_upside_down_is_a_recess() {
        let mut m = cup(60.0, 48.0, 220.0, 18.0);
        for p in &mut m.pos {
            p[2] = 220.0 - p[2];
        }
        let (lo, hi) = ([-60.0, -60.0, 0.0], [60.0, 60.0, 220.0]);
        assert!(rim_cavities(&m, lo, hi, 10.0, 230.0).is_empty());
        assert!(open_face_recesses(&m, lo, hi) > 1.2e6);
    }

    #[test]
    fn band_hull_of_a_cone_slice() {
        let m = cup(60.0, 48.0, 220.0, 18.0);
        let h = band_hull(&m, 50.0, 80.0);
        let r = radial(&h, [0.0, 0.0], 0.0).unwrap();
        assert!((r - 60.0).abs() < 0.5, "{r}");
    }
}
