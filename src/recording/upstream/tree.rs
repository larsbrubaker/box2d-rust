//! Reindex paired C nodes into Rust's single node pool. Leaf indices must
//! remain equal to proxy ids because shapes store their encoded proxy keys.
use super::*;
use crate::{
    bitset::BitSet,
    dynamic_tree::{DynamicTree, TreeNode, ALLOCATED_NODE, ENLARGED_NODE, LEAF_NODE},
    math_functions::Aabb,
    recording::snapshot_structs::r_vec2,
};

pub(super) fn convert(r: &mut Input, b: &mut Vec<u8>) -> Option<()> {
    let mut moved: [BitSet; 3] = Default::default();
    let mut keys = vec![];
    for (kind, set) in moved.iter_mut().enumerate() {
        let header = r.bytes(28)?;
        let end = word(header, 0) as usize;
        let count = word(header, 12) as usize;
        let cap = word(header, 16) as usize;
        if count > cap || cap > 0x3fff_ffff {
            return None;
        }
        let nodes = r.bytes(end.checked_mul(32)?)?;
        r.bytes(end.checked_mul(4)?)?;
        let proxies = r.bytes(cap.checked_mul(24)?)?;
        let mut tree = DynamicTree::new(cap as i32);
        tree.proxy_count = count as i32;
        tree.free_list = -1;
        let mut queue = vec![];
        if count != 0 {
            queue.push((0, -1, false, 0));
        }
        let mut seen = vec![false; end];
        let mut next = cap;
        while let Some((index, parent, right, depth)) = queue.pop() {
            if depth >= 512 || std::mem::replace(seen.get_mut(index)?, true) {
                return None;
            }
            let raw = &nodes[index * 32..index * 32 + 32];
            let bits = word(raw, 24);
            let mut s = SnapReader::new(raw);
            let mut n = TreeNode::default_node();
            n.aabb = Aabb {
                lower_bound: r_vec2(&mut s),
                upper_bound: r_vec2(&mut s),
            };
            n.parent = parent;
            n.flags = ALLOCATED_NODE;
            let id = (bits & 0x3fff_ffff) as usize;
            if bits & 0x4000_0000 != 0 {
                n.flags |= ENLARGED_NODE;
            }
            let slot = if bits & 0x8000_0000 != 0 {
                if id >= cap {
                    return None;
                }
                let mut p = SnapReader::new(&proxies[id * 24..]);
                n.user_data = p.r_u64();
                n.category_bits = p.r_u64();
                if p.r_u32() as usize != index {
                    return None;
                }
                n.flags |= LEAF_NODE;
                if bits & 0x4000_0000 != 0 {
                    set.set_bit_grow(id as u32);
                    keys.push(((id as i32) << 2) | kind as i32);
                }
                id
            } else {
                let slot = next;
                next += 1;
                n.height = word(raw, 28).try_into().ok()?;
                queue.push((id + 1, slot as i32, true, depth + 1));
                queue.push((id, slot as i32, false, depth + 1));
                slot
            };
            *tree.nodes.get_mut(slot)? = n;
            tree.node_count += 1;
            if parent == -1 {
                tree.root = slot as i32;
            } else {
                let p = &mut tree.nodes[parent as usize];
                if right {
                    p.child2 = slot as i32;
                } else {
                    p.child1 = slot as i32;
                }
            }
        }
        if next != cap + count.saturating_sub(1) {
            return None;
        }
        for i in (0..tree.nodes.len()).rev() {
            let n = tree.nodes[i];
            if n.flags == 0 {
                tree.nodes[i].next = tree.free_list;
                tree.free_list = i as i32;
            } else if n.flags & LEAF_NODE == 0 {
                tree.nodes[i].category_bits = tree.nodes[n.child1 as usize].category_bits
                    | tree.nodes[n.child2 as usize].category_bits;
            }
        }
        ser_tree(b, &tree);
    }
    for set in moved {
        ser_bitset(b, &set);
    }
    rec_w_i32(b, keys.len() as i32);
    for k in keys {
        rec_w_i32(b, k);
    }
    Some(())
}
