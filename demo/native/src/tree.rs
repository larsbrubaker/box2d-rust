use box2d_wasm::TreeDemo;

pub struct TreePanel {
    tree: TreeDemo,
    pub values: [f32; 7],
    pub boxes: Vec<f32>,
    pub hits: Vec<i32>,
    pub drag: Option<(bool, [f32; 2], [f32; 2])>,
}

impl TreePanel {
    pub const LABELS: [&'static str; 7] =
        ["Rows", "Columns", "Fill", "Grid", "Ratio", "Move", "Delta"];
    pub fn new() -> Self {
        let n = if cfg!(debug_assertions) { 100 } else { 1000 };
        let tree = TreeDemo::with_size(n);
        Self {
            boxes: tree.leaf_boxes(),
            tree,
            values: [n as f32, n as f32, 0.25, 1., 5., 0.05, 0.1],
            hits: vec![],
            drag: None,
        }
    }

    pub fn tune(&mut self, i: usize, t: f32) {
        let (lo, hi) = [
            (0., 1000.),
            (0., 1000.),
            (0., 1.),
            (0.5, 2.),
            (1., 10.),
            (0., 1.),
            (0., 1.),
        ][i];
        let mut value = lo + (hi - lo) * t.clamp(0., 1.);
        if i < 2 {
            value = value.round();
        } else {
            value = (value * 100.).round_ties_even() / 100.;
        }
        if value == self.values[i] {
            return;
        }
        self.values[i] = value;
        match i {
            0 => self.tree.set_rows(value as i32),
            1 => self.tree.set_columns(value as i32),
            2 => self.tree.set_fill(value),
            3 => self.tree.set_grid(value),
            4 => self.tree.set_ratio(value),
            5 => self.tree.set_move_fraction(value),
            _ => self.tree.set_move_delta(value),
        }
        if i < 5 {
            self.tree.build_tree();
            self.refresh();
        }
    }
    pub fn refresh(&mut self) {
        self.boxes = self.tree.leaf_boxes();
        self.hits = match self.drag {
            Some((true, [x, y], [u, v])) => self.tree.query_aabb(x, y, u, v),
            Some((false, [x, y], [u, v])) if x != u || y != v => self.tree.ray_cast(x, y, u, v),
            _ => vec![],
        };
    }
    pub fn tick(&mut self) -> String {
        self.refresh();
        self.tree.step();
        let n = self.tree.proxy_count();
        let min = (n.max(1) as f32).log2().ceil() as i32 - 1;
        format!(
            "{n} proxies   Height {}   Min {min}   Area {:.1}   Hits {}",
            self.tree.tree_height(),
            self.tree.area_ratio(),
            self.hits.len()
        )
    }
}

#[test]
fn query_and_ray_follow_drag() {
    let mut panel = TreePanel::new();
    panel.tune(0, 0.001);
    panel.tune(1, 0.001);
    panel.tune(2, 1.);
    panel.tune(5, 0.);
    for query in [true, false] {
        panel.drag = Some((query, [-41., -4.], [-39., -4.]));
        panel.tick();
        assert_eq!(panel.hits, [0]);
        panel.drag = Some((query, [-41., -6.], [-39., -6.]));
        panel.tick();
        assert!(panel.hits.is_empty());
    }
    panel.tune(0, 0.);
    assert!(panel.boxes.is_empty());
}
