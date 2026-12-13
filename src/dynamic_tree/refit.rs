//! Batched dynamic tree updates from dynamic_tree.c.
// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
use super::{DynamicTree, ENLARGED_NODE, TREE_STACK_SIZE};
use crate::core::NULL_INDEX;
use crate::math_functions::{aabb_union, is_valid_aabb, Aabb};

impl DynamicTree {
    /// Change a leaf in a batch. Call refit before any query or structural
    /// edit. Shared ancestors are marked just once per batch.
    pub fn mark_proxy_moved(&mut self, id: i32, bounds: Aabb) {
        debug_assert!(is_valid_aabb(bounds));
        let leaf = &mut self.nodes[id as usize];
        debug_assert!(leaf.is_leaf());
        leaf.aabb = bounds;
        leaf.flags |= ENLARGED_NODE;
        let mut parent = leaf.parent;
        while parent != NULL_INDEX {
            let node = &mut self.nodes[parent as usize];
            if node.flags & ENLARGED_NODE != 0 {
                break;
            }
            node.flags |= ENLARGED_NODE;
            parent = node.parent;
        }
    }

    /// Visit dirty branches bottom-up, preserving their flags for the
    /// subsequent partial rebuild. Bounds may shrink as well as grow.
    pub fn refit(&mut self) {
        if self.root == NULL_INDEX || self.nodes[self.root as usize].flags & ENLARGED_NODE == 0 {
            return;
        }
        let mut stack = [0i32; 2 * TREE_STACK_SIZE + 1];
        stack[0] = self.root;
        let mut n = 1;
        while n > 0 {
            n -= 1;
            let item = stack[n];
            if item < 0 {
                let i = (!item) as usize;
                let node = &self.nodes[i];
                self.nodes[i].aabb = aabb_union(
                    self.nodes[node.child1 as usize].aabb,
                    self.nodes[node.child2 as usize].aabb,
                );
            } else {
                let node = &self.nodes[item as usize];
                if !node.is_leaf() && node.flags & ENLARGED_NODE != 0 {
                    stack[n..n + 3].copy_from_slice(&[!item, node.child1, node.child2]);
                    n += 3;
                }
            }
        }
    }

    /// Leaf IDs in the moved subtree since the last rebuild.
    pub fn gather_moved_proxies(&self) -> Vec<i32> {
        let mut out = Vec::new();
        if self.root == NULL_INDEX {
            return out;
        }
        let mut stack = vec![self.root];
        while let Some(i) = stack.pop() {
            let node = &self.nodes[i as usize];
            if node.flags & ENLARGED_NODE == 0 {
                continue;
            }
            if node.is_leaf() {
                out.push(i);
            } else {
                stack.extend([node.child1, node.child2]);
            }
        }
        out
    }
}
