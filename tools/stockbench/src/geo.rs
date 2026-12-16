//! The little geometry the models share.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point2 {
    pub x: f64,
    pub y: f64,
}
impl Point2 {
    pub const fn new(x: f64, y: f64) -> Point2 {
        Point2 { x, y }
    }
}
#[derive(Clone, Debug)]
pub struct Loop(pub Vec<Point2>);
impl Loop {
    pub fn points(&self) -> &[Point2] {
        &self.0
    }
    /// Signed area (positive: counter-clockwise).
    pub fn area(&self) -> f64 {
        let p = &self.0;
        0.5 * (0..p.len()).map(|i| { let (a, b) = (p[i], p[(i + 1) % p.len()]); a.x * b.y - b.x * a.y }).sum::<f64>()
    }
}
/// Loops under the even-odd rule (outer loops and holes, any winding).
#[derive(Clone, Debug, Default)]
pub struct Region(pub Vec<Loop>);
impl Region {
    pub fn loops(&self) -> &[Loop] {
        &self.0
    }
    pub fn bounds(&self) -> Option<(Point2, Point2)> {
        let mut it = self.0.iter().flat_map(|l| l.0.iter());
        let f = it.next()?;
        let (mut lo, mut hi) = (*f, *f);
        for p in it {
            lo = Point2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = Point2::new(hi.x.max(p.x), hi.y.max(p.y));
        }
        Some((lo, hi))
    }
    pub fn contains(&self, p: Point2) -> bool {
        let mut n = 0;
        for l in &self.0 {
            let pts = &l.0;
            for i in 0..pts.len() {
                let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
                if (a.y <= p.y) != (b.y <= p.y) && a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y) > p.x {
                    n += 1;
                }
            }
        }
        n % 2 == 1
    }
    /// Area under the even-odd rule, for loops that do not cross (holes inside outers).
    pub fn area(&self) -> f64 {
        // Outer loops add, holes subtract: a loop's depth is how many others hold its first point.
        self.0.iter().enumerate().map(|(i, l)| {
            let depth = self.0.iter().enumerate().filter(|(j, o)| *j != i && Region(vec![(*o).clone()]).contains(l.0[0])).count();
            if depth % 2 == 0 { l.area().abs() } else { -l.area().abs() }
        }).sum()
    }
    pub fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region {
        Region(vec![Loop(vec![Point2::new(x0, y0), Point2::new(x1, y0), Point2::new(x1, y1), Point2::new(x0, y1)])])
    }
    /// Rotated by `deg` about the origin.
    pub fn rotated(&self, deg: f64) -> Region {
        Region(self.0.iter().map(|l| Loop(l.0.iter().map(|&p| rot(p, deg)).collect())).collect())
    }
}
pub fn rot(p: Point2, deg: f64) -> Point2 {
    let (s, c) = deg.to_radians().sin_cos();
    Point2::new(p.x * c - p.y * s, p.x * s + p.y * c)
}
