//! Convert upstream 1b7aa84's little-endian, 64-bit
//! recordings into the portable Rust format. Never cast file data to structs.
//! Offsets below are for snapshot.c v15. Reject other ABI fingerprints.
use super::{snapshot::*, write::*, RecHeader, REC_MAGIC, REC_VERSION_MAJOR, REC_VERSION_MINOR};
use crate::constants::GRAPH_COLOR_COUNT;
mod export;
mod tree;
pub use export::export_upstream;

struct Input<'a>(&'a [u8]);
impl<'a> Input<'a> {
    fn bytes(&mut self, n: usize) -> Option<&'a [u8]> {
        if n > self.0.len() {
            return None;
        }
        let (b, rest) = self.0.split_at(n);
        self.0 = rest;
        Some(b)
    }
    fn word(&mut self) -> Option<usize> {
        Some(word(self.bytes(4)?, 0) as usize)
    }
    fn count(&mut self, b: &mut Vec<u8>) -> Option<usize> {
        let n = self.word()?;
        if n > self.0.len() {
            return None;
        }
        rec_w_u32(b, n as u32);
        Some(n)
    }
    fn array(&mut self, b: &mut Vec<u8>, size: usize) -> Option<()> {
        let n = self.count(b)?;
        b.extend(self.bytes(n.checked_mul(size)?)?);
        Some(())
    }
}
fn word(v: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(v[i..i + 4].try_into().unwrap())
}
fn flags(b: &mut Vec<u8>, v: &[u8], i: usize) {
    let f = word(v, i);
    // Fixed rotation maps to the angular bit of Rust's three motion locks.
    rec_w_u32(b, (f & !7) | ((f & 1) << 2));
}
const JOINT: [u8; 10] = [0, 1, 2, 8, 9, 3, 4, 5, 6, 7];
fn joints(r: &mut Input, b: &mut Vec<u8>) -> Option<()> {
    for _ in 0..r.count(b)? {
        let j = r.bytes(252)?;
        b.extend(&j[..12]);
        b.extend(&j[16..92]);
        let kind = *JOINT.get(word(j, 12) as usize)?;
        b.push(kind);
        let p = &j[92..];
        match kind {
            0 => b.extend(&p[..103]),
            1 => {}
            2 => b.extend(p),
            3 => b.extend(&p[..115]),
            4 => {
                b.extend(&p[..32]);
                b.extend(&p[36..44]);
                b.extend(&p[32..36]);
                b.extend(&p[44..123]);
            }
            5 => b.extend(&p[..104]),
            6 => b.extend(&p[..119]),
            7 => {
                b.extend(&p[56..58]);
                b.extend(&p[..56]);
                b.push(p[58]);
            }
            8 => {
                b.extend(&p[..32]);
                b.extend(&p[64..68]);
            }
            9 => {
                b.extend(&p[..32]);
                b.extend(&p[84..88]);
                b.extend(&p[40..80]);
                b.extend(&p[32..40]);
                b.extend(&p[80..84]);
            }
            _ => return None,
        }
    }
    Some(())
}
fn contacts(
    r: &mut Input,
    b: &mut Vec<u8>,
    validated: bool,
    patches: &mut Vec<(usize, usize)>,
) -> Option<()> {
    for _ in 0..r.count(b)? {
        b.extend(r.bytes(36)?);
        if validated {
            r.bytes(8)?;
        }
        let c = r.bytes(164)?;
        // Body ids are absent in release snapshots. Resolve from shape slots.
        for i in [12, 16] {
            patches.push((b.len(), word(c, i) as usize));
            rec_w_u32(b, 0);
        }
        b.extend(&c[..8]);
        b.extend(&c[12..48]);
        for p in c[48..136].chunks_exact(44) {
            b.extend(&p[..20]);
            b.extend(&p[36..40]);
            b.extend(&p[20..36]);
            b.extend(&p[40..43]);
        }
        if word(c, 136) > 2 {
            return None;
        }
        b.extend(&c[136..156]);
        b.extend(&c[8..12]);
        b.extend(&c[156..]);
    }
    Some(())
}
fn shapes<'a>(r: &mut Input<'a>, b: &mut Vec<u8>) -> Option<&'a [u8]> {
    let count = r.count(b)?;
    let slots = r.bytes(count.checked_mul(280)?)?;
    let n = r.word()?;
    let fat = r.bytes(n.checked_mul(16)?)?;
    for (i, s) in slots.chunks_exact(280).enumerate() {
        b.extend(&s[..20]);
        b.extend(&s[24..52]);
        b.extend(&s[56..80]);
        b.extend(fat.get(i * 16..i * 16 + 16)?);
        b.extend(&s[80..92]);
        b.extend(&s[96..116]);
        rec_w_u64(b, 0);
        let kind = word(s, 20) as usize;
        b.push(kind as u8);
        let length = [12, 20, 16, 144, 36].get(kind)?;
        b.extend(&s[128..128 + length]);
        b.extend(&s[272..279]);
        b.push(0);
    }
    Some(slots)
}
fn snapshot(data: &[u8], b: &mut Vec<u8>) -> Option<()> {
    let mut r = Input(data);
    let h = r.bytes(16)?;
    if word(h, 0) != SNAP_MAGIC || word(h, 4) != 15 {
        return None;
    }
    let double = crate::core::is_double_precision();
    if (word(h, 12) & 2 != 0) != double {
        return None;
    }
    let validated = match (word(h, 8), word(h, 12)) {
        (0x8ed8d0ce, 0) | (0x6eb343a6, 2) => false,
        (0x97cece36, 1) | (0xc174875e, 3) => true,
        _ => return None,
    };
    SnapHeader::current().write(b);
    let config = r.bytes(89)?;
    b.extend(&config[..20]);
    b.push((config[88] >> 4) & 1);
    b.extend(&config[20..84]);
    b.push((config[88] & 11) | 16);
    for _ in 0..7 {
        let next = r.bytes(4)?;
        r.array(b, 4)?;
        b.extend(next);
    }
    let mut patches = Vec::new();
    for _ in 0..r.count(b)? {
        b.extend(r.bytes(4)?);
        for _ in 0..r.count(b)? {
            let end = if double { 116 } else { 92 };
            let v = r.bytes(end + 4)?;
            b.extend(&v[..end]);
            flags(b, v, end);
        }
        for _ in 0..r.count(b)? {
            let v = r.bytes(32)?;
            b.extend(&v[..12]);
            flags(b, v, 12);
            b.extend(&v[16..]);
        }
        joints(&mut r, b)?;
        contacts(&mut r, b, validated, &mut patches)?;
        r.array(b, 4)?;
    }
    for _ in 0..r.count(b)? {
        let v = r.bytes(104)?;
        rec_w_u64(b, 0);
        b.extend(&v[8..64]);
        b.extend(&v[68..72]);
        b.extend(&v[64..68]);
        b.extend(&v[72..80]);
        flags(b, v, 80);
        b.extend(&v[84..90]);
        let name = v[90..101].split(|&c| c == 0).next()?;
        rec_w_u16(b, name.len() as u16);
        b.extend(name);
    }
    let slots = shapes(&mut r, b)?;
    r.array(b, 64)?;
    for _ in 0..r.count(b)? {
        let j = r.bytes(72)?;
        rec_w_u64(b, 0);
        b.extend(&j[8..60]);
        b.push(*JOINT.get(word(j, 60) as usize)?);
        b.extend(&j[64..67]);
    }
    for _ in 0..r.count(b)? {
        let v = r.bytes(18)?;
        b.extend(&v[..12]);
        b.extend(&v[16..]);
        if word(v, 0) == u32::MAX {
            rec_w_u32(b, 0);
        } else {
            b.extend(&v[12..16]);
            b.extend(r.bytes((word(v, 12) as usize).checked_mul(4)?)?);
        }
    }
    for _ in 0..r.count(b)? {
        b.extend(r.bytes(4)?);
        for _ in 0..3 {
            for _ in 0..r.count(b)? {
                b.extend(&r.bytes(8)?[..6]);
            }
        }
    }
    for _ in 0..r.count(b)? {
        b.extend(r.bytes(16)?);
        r.array(b, 4)?;
        r.array(b, 12)?;
        r.array(b, 12)?;
    }
    tree::convert(&mut r, b)?;
    let cap = r.word()?;
    let count = r.word()?;
    if count > cap || (cap != 0 && !cap.is_power_of_two()) {
        return None;
    }
    rec_w_u32(b, count as u32);
    rec_w_u32(b, cap as u32);
    b.extend(r.bytes(cap.checked_mul(8)?)?);
    for color in 0..GRAPH_COLOR_COUNT {
        if color != GRAPH_COLOR_COUNT - 1 {
            let n = r.count(b)?;
            rec_w_u32(b, n as u32);
            b.extend(r.bytes(n.checked_mul(8)?)?);
        }
        contacts(&mut r, b, validated, &mut patches)?;
        joints(&mut r, b)?;
    }
    for (offset, id) in patches {
        if id >= slots.len() / 280 {
            return None;
        }
        b[offset..offset + 4].copy_from_slice(&slots[id * 280 + 4..id * 280 + 8]);
    }
    r.0.is_empty().then_some(())
}

// recording_ops.inl groups constructors with their own joint types.
fn opcode(code: u8) -> Option<u8> {
    Some(match code {
        0x01..=0x0c
        | 0x10
        | 0x11
        | 0x20..=0x3d
        | 0x40..=0x45
        | 0x50..=0x60
        | 0x70..=0x73
        | 0x80
        | 0xe0..=0xe6
        | 0xf1
        | 0xf2 => code,
        0x0d | 0x0e => code + 1,
        0x90..=0x97 | 0x99..=0xa2 => code + 7,
        0x98 => 0x90,
        0xa3 => 0x92,
        0xa4 => 0x91,
        0xa5..=0xae => code + 5,
        0xaf => 0xd4,
        0xb0..=0xb1 => code + 0x26,
        0xb2 => 0xd5,
        0xb3..=0xb5 => code + 0x25,
        0xb6 => 0x93,
        0xb7..=0xbf => code - 3,
        0xc0 => 0x94,
        0xc1..=0xc9 => code - 4,
        0xca => 0x95,
        0xcb..=0xce => code - 5,
        0xcf => 0x96,
        0xd0..=0xd9 => code - 6,
        0xda => 0xdb,
        _ => return None,
    })
}
pub(super) fn convert(data: &[u8], mut h: RecHeader) -> Option<Vec<u8>> {
    if h.magic != REC_MAGIC
        || h.pointer_width != 8
        || h.big_endian != 0
        || !h.length_scale.is_finite()
        || h.length_scale <= 0.
    {
        return None;
    }
    let mut r = Input(data.get(RecHeader::SIZE..)?);
    let mut out = vec![0; RecHeader::SIZE];
    snapshot(r.bytes(h.snapshot_size.try_into().ok()?)?, &mut out)?;
    h.version_major = REC_VERSION_MAJOR;
    h.version_minor = REC_VERSION_MINOR;
    h.snapshot_size = (out.len() - RecHeader::SIZE) as u64;
    let mut header = vec![];
    h.write(&mut header);
    out[..RecHeader::SIZE].copy_from_slice(&header);
    while !r.0.is_empty() {
        let record = r.word()?;
        let code = record as u8;
        let n = record >> 8;
        let p = r.bytes(n)?;
        let len = n + if matches!(code, 0x10 | 0x38) { 2 } else { 0 };
        if len >= 1 << 24 {
            return None;
        }
        rec_w_u32(&mut out, (len as u32) << 8 | opcode(code)? as u32);
        match code {
            0x10 | 0x38 => {
                let i = if code == 0x10 { n.checked_sub(15)? } else { 8 };
                if i >= n {
                    return None;
                }
                let (a, b) = p.split_at(i);
                out.extend(a);
                out.extend([0, 0]);
                out.extend(b);
            }
            // The C pogo definition places rest length after damping.
            0xb2 if n == 121 => {
                out.extend(&p[..89]);
                out.extend(&p[97..101]);
                out.extend(&p[89..97]);
                out.extend(&p[101..]);
            }
            // The C revolute definition groups the spring torque with hertz.
            0xc0 if n == 124 => {
                out.extend(&p[..94]);
                out.extend(&p[98..112]);
                out.extend(&p[94..98]);
                out.extend(&p[112..]);
            }
            _ => out.extend(p),
        }
    }
    Some(out)
}

// Captured with b2World_StartRecording at 1b7aa84, single release and
// double validation builds. Start in contact, release rotation, apply an
// impulse, create a second circle and hinge, then ray cast before each step.
#[test]
fn import_and_seek() {
    let single = &include_bytes!("upstream/b2single.b2rec")[..];
    let double = &include_bytes!("upstream/b2double.b2rec")[..];
    let (data, other) = if crate::core::is_double_precision() {
        (double, single)
    } else {
        (single, double)
    };
    assert!(super::RecPlayer::create(other).is_none());
    let result = super::replay_buffer(data);
    assert!(result.ok && !result.diverged);
    assert_eq!((result.steps, result.hash_checks), (32, 33));
    let mut p = super::RecPlayer::create(data).unwrap();
    for frame in [32, 7, 0, 1, 12, 31] {
        p.seek_frame(frame);
        assert_eq!(p.frame(), frame);
        assert!(!p.has_diverged());
        // Queries precede their steps in this fixture. Frame 1 consumes
        // both the leading query and the query before step 2.
        let queries = match frame {
            0 | 32 => 0,
            1 => 2,
            _ => 1,
        };
        assert_eq!(p.frame_query_count(), queries);
    }
    assert!(super::validate_replay(p.recording_bytes()));
    for validation in [false, true] {
        let output = export_upstream(p.recording_bytes(), validation).unwrap();
        let h = RecHeader::read(&output).unwrap();
        assert_eq!(
            (h.version_major, h.version_minor, h.validation_enabled),
            (4, 1, validation as u8)
        );
        let result = super::replay_buffer(&output);
        assert!(result.ok && !result.diverged);
        assert_eq!((result.steps, result.hash_checks), (32, 33));
    }
    let mut corrupt = data.to_vec();
    corrupt[40] ^= 1;
    assert!(super::RecPlayer::create(&corrupt).is_none());
    for len in [0, 31, 32, 56, 128, 512, 1024, data.len() - 1] {
        assert!(super::RecPlayer::create(&data[..len]).is_none());
    }
}
