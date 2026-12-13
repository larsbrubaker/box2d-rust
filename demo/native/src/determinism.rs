use box2d_wasm::SimWorld;

#[derive(Default)]
pub struct Hinges {
    pub reference: Option<(u64, u32)>,
    pub result: Option<(u64, u32)>,
    pub selected: usize,
    pub snapshots: Vec<(u64, Vec<u8>)>,
}

impl Hinges {
    pub fn new(s: &mut SimWorld, rollback: bool) -> Self {
        s.create_hinges();
        let mut h = Self::default();
        if rollback {
            h.snapshots.push((0, s.snapshot()));
        }
        h
    }

    pub fn resume(&mut self, step: u64) {
        self.result = None;
        if self.reference.is_none() {
            self.snapshots.retain(|(t, _)| *t <= step);
        }
    }

    pub fn advance(&mut self, s: &mut SimWorld, frame: u64, info: &mut String) {
        if self.result.is_some() {
            return;
        }
        let step = frame + 1;
        if self.snapshots.is_empty() {
            s.hinge_queries(step);
        } else if self.reference.is_none() && step.is_multiple_of(20) {
            self.snapshots.push((step, s.snapshot()));
        }
        if s.hinges_complete() {
            let hash = s.hash_body_transforms(&(1..=80).collect::<Vec<_>>());
            let result = (frame, hash);
            self.result = Some(result);
            let label = match self.reference {
                Some(r) if r == result => "Match",
                Some(_) => "MISMATCH",
                None if !self.snapshots.is_empty() => {
                    self.reference = Some(result);
                    "Reference"
                }
                None => "Falling Hinges",
            };
            *info = format!("{label}   sleep step {frame}   hash 0x{hash:08X}");
        }
    }
}
