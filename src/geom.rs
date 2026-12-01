//! The little linear algebra the analysis needs: 3-vectors as plain arrays and
//! rigid transforms. Everything is in millimetres once it leaves `model`.

pub type V3 = [f64; 3];

pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub fn mul(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
pub fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
pub fn unit(a: V3) -> Option<V3> {
    let n = norm(a);
    (n > 1e-12).then(|| mul(a, 1.0 / n))
}
/// Distance from `p` to the line through `o` along unit `d`.
pub fn line_dist(p: V3, o: V3, d: V3) -> f64 {
    let v = sub(p, o);
    norm(sub(v, mul(d, dot(v, d))))
}

/// A rigid transform: `p -> r * p + t`, `r` stored as rows.
#[derive(Clone, Copy, Debug)]
pub struct Xform {
    pub r: [V3; 3],
    pub t: V3,
}

impl Xform {
    pub const IDENTITY: Xform = Xform {
        r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: [0.0; 3],
    };

    /// The frame with the given origin and axes, as the map from its local
    /// coordinates to the enclosing ones (axes become the columns of `r`).
    pub fn from_axes(origin: V3, x: V3, y: V3, z: V3) -> Xform {
        Xform {
            r: [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]],
            t: origin,
        }
    }

    pub fn dir(&self, v: V3) -> V3 {
        [dot(self.r[0], v), dot(self.r[1], v), dot(self.r[2], v)]
    }
    pub fn point(&self, p: V3) -> V3 {
        add(self.dir(p), self.t)
    }
    /// `self * other`: apply `other` first.
    pub fn then(&self, other: &Xform) -> Xform {
        let col = |j: usize| self.dir([other.r[0][j], other.r[1][j], other.r[2][j]]);
        let (c0, c1, c2) = (col(0), col(1), col(2));
        Xform {
            r: [
                [c0[0], c1[0], c2[0]],
                [c0[1], c1[1], c2[1]],
                [c0[2], c1[2], c2[2]],
            ],
            t: self.point(other.t),
        }
    }
    pub fn inverse(&self) -> Xform {
        let r = [
            [self.r[0][0], self.r[1][0], self.r[2][0]],
            [self.r[0][1], self.r[1][1], self.r[2][1]],
            [self.r[0][2], self.r[1][2], self.r[2][2]],
        ];
        let inv = Xform { r, t: [0.0; 3] };
        Xform { r, t: mul(inv.dir(self.t), -1.0) }
    }
}

/// An axis-aligned box that grows to hold what it is given.
#[derive(Clone, Copy, Debug)]
pub struct Aabb {
    pub min: V3,
    pub max: V3,
}

impl Aabb {
    pub const EMPTY: Aabb = Aabb { min: [f64::INFINITY; 3], max: [f64::NEG_INFINITY; 3] };

    pub fn grow(&mut self, p: V3) {
        for i in 0..3 {
            self.min[i] = self.min[i].min(p[i]);
            self.max[i] = self.max[i].max(p[i]);
        }
    }
    pub fn is_empty(&self) -> bool {
        self.min[0] > self.max[0]
    }
    pub fn center(&self) -> V3 {
        mul(add(self.min, self.max), 0.5)
    }
    pub fn size(&self) -> V3 {
        sub(self.max, self.min)
    }
}
