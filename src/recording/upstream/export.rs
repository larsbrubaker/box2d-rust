//! Inverse of the v15 reader. Build the 64-bit C layout field by field,
//! including padding. No host pointers or Rust structure bytes go on disk.
use super::*;

fn joint_type(tag: u8) -> Option<u32> {
    JOINT.iter().position(|&t| t == tag).map(|i| i as u32)
}

fn joints(r: &mut Input, b: &mut Vec<u8>) -> Option<()> {
    for _ in 0..r.count(b)? {
        let common = r.bytes(88)?;
        let tag = r.bytes(1)?[0];
        b.extend(&common[..12]);
        rec_w_u32(b, joint_type(tag)?);
        b.extend(&common[12..]);
        let start = b.len();
        match tag {
            4 => {
                b.extend(r.bytes(32)?);
                let torque = r.bytes(8)?;
                b.extend(r.bytes(4)?);
                b.extend(torque);
                b.extend(r.bytes(79)?);
            }
            7 => {
                let locks = r.bytes(2)?;
                b.extend(r.bytes(56)?);
                b.extend(locks);
                b.extend(r.bytes(1)?);
            }
            8 => {
                b.extend(r.bytes(32)?);
                b.resize(start + 64, 0);
                b.extend(r.bytes(4)?);
            }
            9 => {
                b.extend(r.bytes(32)?);
                let extra = r.bytes(4)?;
                let spring = r.bytes(40)?;
                b.extend(r.bytes(8)?);
                b.extend(spring);
                b.extend(r.bytes(4)?);
                b.extend(extra);
            }
            _ => b.extend(r.bytes(*[103, 0, 160, 115, 0, 104, 119].get(tag as usize)?)?),
        }
        b.resize(start + 160, 0);
    }
    Some(())
}

fn contacts(
    r: &mut Input,
    b: &mut Vec<u8>,
    validate: bool,
    patches: &mut Vec<(usize, usize)>,
) -> Option<()> {
    for _ in 0..r.count(b)? {
        b.extend(r.bytes(36)?);
        let ids = r.bytes(8)?;
        if validate {
            b.extend(ids)
        }
        for i in [0, 4] {
            patches.push((b.len() + i, word(ids, i) as usize));
        }
        b.extend(r.bytes(8)?);
        let flags = b.len();
        rec_w_u32(b, 0);
        b.extend(r.bytes(36)?);
        for _ in 0..2 {
            b.extend(r.bytes(20)?);
            let impulse = r.bytes(4)?;
            b.extend(r.bytes(16)?);
            b.extend(impulse);
            b.extend(r.bytes(3)?);
            b.push(0);
        }
        b.extend(r.bytes(20)?);
        b[flags..flags + 4].copy_from_slice(r.bytes(4)?);
        b.extend(r.bytes(8)?);
    }
    Some(())
}

fn shapes(r: &mut Input, b: &mut Vec<u8>) -> Option<()> {
    let mut fat = vec![];
    let count = r.count(b)?;
    for _ in 0..count {
        let mut s = [0; 280];
        s[..20].copy_from_slice(r.bytes(20)?);
        s[24..52].copy_from_slice(r.bytes(28)?);
        s[56..80].copy_from_slice(r.bytes(24)?);
        fat.extend_from_slice(r.bytes(16)?);
        s[80..92].copy_from_slice(r.bytes(12)?);
        s[96..116].copy_from_slice(r.bytes(20)?);
        r.bytes(8)?;
        let kind = r.bytes(1)?[0];
        s[20] = kind;
        let len = *[12, 20, 16, 144, 36].get(kind as usize)?;
        s[128..128 + len].copy_from_slice(r.bytes(len)?);
        s[272..279].copy_from_slice(r.bytes(7)?);
        r.bytes(1)?;
        b.extend(s);
    }
    rec_w_u32(b, count as u32);
    b.extend(fat);
    Some(())
}

// C stores sibling pairs and a distinct proxy pool. Retain the Rust leaf
// numbers as proxy ids so shape keys remain valid without a second remap.
fn tree(r: &mut Input, b: &mut Vec<u8>, moved: &[u8]) -> Option<()> {
    use crate::dynamic_tree::{ALLOCATED_NODE, LEAF_NODE};
    let header = r.bytes(20)?;
    let count = word(header, 12) as usize;
    let cap = word(header, 16) as usize;
    let raw = r.bytes(cap.checked_mul(52)?)?;
    if count > cap || cap >= 1 << 30 {
        return None;
    }
    let end = 2 * count.max(1);
    let mut parents = vec![u32::MAX; end];
    let mut nodes = vec![[0u8; 32]; end];
    // An all-zero empty root would point to its own sibling pair.
    for node in &mut nodes[count.min(1)..2] {
        for (i, x) in [
            f32::INFINITY,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::NEG_INFINITY,
        ]
        .iter()
        .enumerate()
        {
            node[i * 4..i * 4 + 4].copy_from_slice(&x.to_le_bytes());
        }
        node[24..28].copy_from_slice(&0xbfff_ffffu32.to_le_bytes());
    }
    let mut proxies = vec![[0u8; 24]; cap.max(1)];
    let mut seen = vec![false; cap];
    let mut stack = vec![];
    if count != 0 {
        stack.push((word(header, 0) as usize, 0));
    }
    let mut next = 2;
    let mut leaves = 0;
    while let Some((slot, index)) = stack.pop() {
        if std::mem::replace(seen.get_mut(slot)?, true) {
            return None;
        }
        let src = &raw[slot * 52..][..52];
        let flags = u16::from_le_bytes(src[50..52].try_into().ok()?);
        if flags & ALLOCATED_NODE == 0 {
            return None;
        }
        let dst = &mut nodes[index];
        dst[..16].copy_from_slice(&src[..16]);
        let bits = if flags & LEAF_NODE != 0 {
            leaves += 1;
            let proxy = &mut proxies[slot];
            proxy[..8].copy_from_slice(&src[32..40]);
            proxy[8..16].copy_from_slice(&src[16..24]);
            proxy[16..20].copy_from_slice(&(index as u32).to_le_bytes());
            proxy[20..].fill(255);
            dst[28..].copy_from_slice(&src[32..36]);
            let dirty = moved.get(slot / 8).copied().unwrap_or(0) & (1 << (slot % 8)) != 0;
            0x80000000 | ((dirty as u32) << 30) | slot as u32
        } else {
            if next >= end {
                return None;
            }
            parents[next..next + 2].fill(index as u32);
            stack.push((word(src, 28) as usize, next + 1));
            stack.push((word(src, 24) as usize, next));
            dst[28..30].copy_from_slice(&src[48..50]);
            next += 2;
            (next - 2) as u32
        };
        dst[24..28].copy_from_slice(&bits.to_le_bytes());
    }
    if leaves != count || next != end {
        return None;
    }
    for i in (2..end).rev() {
        if nodes[i][27] & 0x40 != 0 {
            nodes[parents[i] as usize][27] |= 0x40;
        }
    }
    let mut free = u32::MAX;
    for (i, p) in proxies.iter_mut().enumerate().rev() {
        if p[20] != 255 {
            p[16..20].fill(255);
            p[20..].copy_from_slice(&free.to_le_bytes());
            free = i as u32;
        }
    }
    for n in [
        end as u32,
        end as u32,
        u32::MAX,
        count as u32,
        proxies.len() as u32,
        free,
        0,
    ] {
        rec_w_u32(b, n)
    }
    for node in nodes {
        b.extend(node)
    }
    for parent in parents {
        rec_w_u32(b, parent)
    }
    for proxy in proxies {
        b.extend(proxy)
    }
    Some(())
}

fn bitset<'a>(r: &mut Input<'a>) -> Option<&'a [u8]> {
    let n = r.word()?;
    let cap = r.word()?;
    r.bytes(cap.checked_mul(8)?)?.get(..n.checked_mul(8)?)
}

fn flags(r: &mut Input, b: &mut Vec<u8>) -> Option<()> {
    let f = r.word()? as u32;
    // Linear body locks have no equivalent in Box2D 4.1.
    if f & 3 != 0 {
        return None;
    }
    rec_w_u32(b, (f & !7) | ((f & 4) >> 2));
    Some(())
}

fn snapshot(data: &[u8], b: &mut Vec<u8>, validate: bool) -> Option<()> {
    let mut r = Input(data);
    if !SnapReader::new(r.bytes(16)?).r_header().is_compatible() {
        return None;
    }
    let double = crate::core::is_double_precision();
    let mode = 2 * usize::from(double) + usize::from(validate);
    let layout = [0x8ed8d0ce, 0x97cece36, 0x6eb343a6, 0xc174875e][mode];
    for v in [SNAP_MAGIC, 15, layout, mode as u32] {
        rec_w_u32(b, v)
    }
    let config = r.bytes(86)?;
    if config[85] & 16 == 0 {
        return None;
    }
    b.extend(&config[..20]);
    b.extend(&config[21..85]);
    rec_w_u32(b, 0); // arena reservation
    b.push((config[85] & 11) | (config[20] << 4));
    let mut patches = Vec::new();
    for _ in 0..7 {
        let n = r.word()?;
        let ids = r.bytes(n.checked_mul(4)?)?;
        b.extend(r.bytes(4)?);
        rec_w_u32(b, n as u32);
        b.extend(ids);
    }
    for _ in 0..r.count(b)? {
        b.extend(r.bytes(4)?);
        for _ in 0..r.count(b)? {
            b.extend(r.bytes(if double { 116 } else { 92 })?);
            flags(&mut r, b)?;
        }
        for _ in 0..r.count(b)? {
            b.extend(r.bytes(12)?);
            flags(&mut r, b)?;
            b.extend(r.bytes(16)?);
        }
        joints(&mut r, b)?;
        contacts(&mut r, b, validate, &mut patches)?;
        r.array(b, 4)?;
    }
    let mut encoded = Vec::new();
    for _ in 0..r.count(b)? {
        let start = b.len();
        r.bytes(8)?;
        rec_w_u64(b, 0);
        let fields = r.bytes(56)?;
        let local = word(fields, 4) as i32;
        // Upstream packs static body indices below -1. Rust looks up
        // these bodies directly, so the stored index cannot be copied.
        encoded.push(match word(fields, 0) {
            0 => local.checked_add(2)?.checked_neg()?,
            2 => local,
            _ => -1,
        });
        b.extend(fields);
        let safety = r.bytes(4)?;
        b.extend(r.bytes(4)?);
        b.extend(safety);
        b.extend(r.bytes(8)?);
        flags(&mut r, b)?;
        b.extend(r.bytes(6)?);
        let n = u16::from_le_bytes(r.bytes(2)?.try_into().ok()?) as usize;
        b.extend(&r.bytes(n)?[..n.min(11)]);
        b.resize(start + 104, 0);
    }
    shapes(&mut r, b)?;
    r.array(b, 64)?;
    for _ in 0..r.count(b)? {
        r.bytes(8)?;
        rec_w_u64(b, 0);
        b.extend(r.bytes(52)?);
        rec_w_u32(b, joint_type(r.bytes(1)?[0])?);
        b.extend(r.bytes(3)?);
        b.extend([0; 5]);
    }
    for _ in 0..r.count(b)? {
        b.extend(r.bytes(12)?);
        let generation = r.bytes(2)?;
        let count = r.count(b)?;
        b.extend(generation);
        b.extend(r.bytes(count.checked_mul(4)?)?);
    }
    for _ in 0..r.count(b)? {
        b.extend(r.bytes(4)?);
        for _ in 0..3 {
            for _ in 0..r.count(b)? {
                b.extend(r.bytes(6)?);
                b.extend([0; 2]);
            }
        }
    }
    for _ in 0..r.count(b)? {
        b.extend(r.bytes(16)?);
        r.array(b, 4)?;
        r.array(b, 12)?;
        r.array(b, 12)?;
    }
    let mut trees = Input(r.0);
    for _ in 0..3 {
        let h = r.bytes(20)?;
        r.bytes((word(h, 16) as usize).checked_mul(52)?)?;
    }
    for _ in 0..3 {
        tree(&mut trees, b, bitset(&mut r)?)?;
    }
    let moves = r.word()?;
    r.bytes(moves.checked_mul(4)?)?;
    let count = r.word()?;
    let cap = r.word()?;
    rec_w_u32(b, cap as u32);
    rec_w_u32(b, count as u32);
    b.extend(r.bytes(cap.checked_mul(8)?)?);
    for color in 0..GRAPH_COLOR_COUNT {
        if color != GRAPH_COLOR_COUNT - 1 {
            let bits = bitset(&mut r)?;
            rec_w_u32(b, (bits.len() / 8) as u32);
            b.extend(bits);
        }
        contacts(&mut r, b, validate, &mut patches)?;
        joints(&mut r, b)?;
    }
    for (offset, id) in patches {
        b[offset..offset + 4].copy_from_slice(&encoded.get(id)?.to_le_bytes());
    }
    r.0.is_empty().then_some(())
}

/// Convert a portable Rust recording to Box2D 4.1, snapshot 15, 64-bit
/// little endian. Select the target viewer's validation setting. Returns
/// None for incompatible features (e.g. per-body linear locks) or layout.
pub fn export_upstream(data: &[u8], validate: bool) -> Option<Vec<u8>> {
    let mut h = RecHeader::read(data)?;
    if h.magic != REC_MAGIC
        || (h.version_major, h.version_minor) != (REC_VERSION_MAJOR, REC_VERSION_MINOR)
        || h.big_endian != 0
    {
        return None;
    }
    let mut r = Input(data.get(RecHeader::SIZE..)?);
    let mut b = vec![0; RecHeader::SIZE];
    snapshot(r.bytes(h.snapshot_size.try_into().ok()?)?, &mut b, validate)?;
    h.version_major = 4;
    h.version_minor = 1;
    h.pointer_width = 8;
    h.validation_enabled = validate as u8;
    h.snapshot_size = (b.len() - RecHeader::SIZE) as u64;
    let mut header = vec![];
    h.write(&mut header);
    b[..RecHeader::SIZE].copy_from_slice(&header);
    let mut codes = [0; 256];
    for code in 1..=255 {
        if let Some(tag) = super::opcode(code) {
            codes[tag as usize] = code
        }
    }
    while !r.0.is_empty() {
        let record = r.word()?;
        let code = codes[record & 255];
        if code == 0 {
            return None;
        }
        let p = r.bytes(record >> 8)?;
        let n = p.len();
        let start = b.len();
        rec_w_u32(&mut b, 0);
        match code {
            0x10 | 0x38 => {
                let i = if code == 0x10 { n.checked_sub(17)? } else { 8 };
                if p.get(i..i + 2)? != [0, 0] {
                    return None;
                }
                b.extend(&p[..i]);
                b.extend(&p[i + 2..]);
            }
            0xb2 if n == 121 => {
                b.extend(&p[..89]);
                b.extend(&p[93..101]);
                b.extend(&p[89..93]);
                b.extend(&p[101..]);
            }
            0xc0 if n == 124 => {
                b.extend(&p[..94]);
                b.extend(&p[108..112]);
                b.extend(&p[94..108]);
                b.extend(&p[112..]);
            }
            _ => b.extend(p),
        }
        let op = ((b.len() - start - 4) as u32) << 8 | code as u32;
        b[start..start + 4].copy_from_slice(&op.to_le_bytes());
    }
    Some(b)
}
