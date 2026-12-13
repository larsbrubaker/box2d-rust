// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT
use super::*;

/// Capture only the topology. Workers need no access to changing solver state.
pub(crate) struct SplitInput {
    body_count: usize,
    contacts: Vec<[i32; 2]>,
    joints: Vec<[i32; 2]>,
}
pub(crate) struct Components {
    parents: Vec<i32>,
    root_map: Vec<i32>,
    component_body_counts: Vec<i32>,
    component_contact_counts: Vec<i32>,
    component_joint_counts: Vec<i32>,
}

impl SplitInput {
    pub(crate) fn capture(world: &World, base_id: i32) -> Self {
        let island = &world.islands[base_id as usize];
        debug_assert!(island.constraint_remove_count > 0);
        debug_assert_eq!(island.set_index, AWAKE_SET);
        validate_island(world, base_id);
        let index = |id: i32| world.bodies[id as usize].island_index;
        Self {
            body_count: island.bodies.len(),
            contacts: island
                .contacts
                .iter()
                .map(|l| [index(l.body_id_a), index(l.body_id_b)])
                .collect(),
            joints: island
                .joints
                .iter()
                .map(|l| [index(l.body_id_a), index(l.body_id_b)])
                .collect(),
        }
    }
    pub(crate) fn compute(self) -> Option<Components> {
        let Self {
            body_count: base_body_count,
            contacts,
            joints,
        } = self;
        // Arena scratch in C; plain Vecs here.
        let mut parents: Vec<i32> = (0..base_body_count as i32).collect();
        let mut contact_counts: Vec<i32> = vec![0; base_body_count];
        let mut joint_counts: Vec<i32> = vec![0; base_body_count];
        let mut ranks: Vec<i32> = vec![0; base_body_count];

        // Union over contacts, tracking per-component contact counts
        for [island_index_a, island_index_b] in contacts {
            // Only connect non-static bodies
            if island_index_a != NULL_INDEX && island_index_b != NULL_INDEX {
                island_union(
                    &mut parents,
                    &mut ranks,
                    island_index_a,
                    island_index_b,
                    &mut contact_counts,
                    &mut joint_counts,
                );
                let root = island_find_parent(&mut parents, island_index_a);
                contact_counts[root as usize] += 1;
            } else {
                let island_index = if island_index_a != NULL_INDEX {
                    island_index_a
                } else {
                    island_index_b
                };
                let root = island_find_parent(&mut parents, island_index);
                contact_counts[root as usize] += 1;
            }
        }

        // Union over joints, tracking per-component joint counts
        for [island_index_a, island_index_b] in joints {
            // Only connect non-static bodies
            if island_index_a != NULL_INDEX && island_index_b != NULL_INDEX {
                island_union(
                    &mut parents,
                    &mut ranks,
                    island_index_a,
                    island_index_b,
                    &mut contact_counts,
                    &mut joint_counts,
                );
                let root = island_find_parent(&mut parents, island_index_a);
                joint_counts[root as usize] += 1;
            } else {
                let island_index = if island_index_a != NULL_INDEX {
                    island_index_a
                } else {
                    island_index_b
                };
                let root = island_find_parent(&mut parents, island_index);
                joint_counts[root as usize] += 1;
            }
        }

        // Flatten all parent indices and count connected components.
        let mut component_count = 0usize;
        #[allow(clippy::needless_range_loop)]
        for i in 0..base_body_count {
            let root = island_find_parent(&mut parents, i as i32);
            parents[i] = root;
            if root == i as i32 {
                component_count += 1;
            }
        }

        if component_count == 1 {
            return None;
        }
        // Map from body index to new island index. Only set for root bodies.
        let mut root_map: Vec<i32> = vec![NULL_INDEX; base_body_count];

        let mut component_body_counts: Vec<i32> = vec![0; component_count];
        let mut component_contact_counts: Vec<i32> = vec![0; component_count];
        let mut component_joint_counts: Vec<i32> = vec![0; component_count];
        let mut island_count = 0usize;

        // Find the root body for each body and create islands as needed.
        // Extract per-component counts from the root nodes' accumulated counts.
        #[allow(clippy::needless_range_loop)]
        for i in 0..base_body_count {
            let root_index = parents[i] as usize;
            if root_map[root_index] == NULL_INDEX {
                root_map[root_index] = island_count as i32;
                component_body_counts[island_count] = 0;
                component_contact_counts[island_count] = contact_counts[root_index];
                component_joint_counts[island_count] = joint_counts[root_index];
                island_count += 1;
            }

            component_body_counts[root_map[root_index] as usize] += 1;
        }

        debug_assert!(island_count == component_count);

        Some(Components {
            parents,
            root_map,
            component_body_counts,
            component_contact_counts,
            component_joint_counts,
        })
    }

    pub(crate) fn finish(world: &mut World, base_id: i32, components: Option<Components>) {
        let Some(Components {
            mut parents,
            root_map,
            component_body_counts,
            component_contact_counts,
            component_joint_counts,
        }) = components
        else {
            world.islands[base_id as usize].constraint_remove_count = 0;
            return;
        };
        let island_count = component_body_counts.len();
        // Detach the base island's arrays. (The C caches raw pointers because
        // b2CreateIsland may reallocate the island array; taking the Vecs is the
        // owned equivalent and also protects them from b2DestroyIsland.)
        let base_body_ids = std::mem::take(&mut world.islands[base_id as usize].bodies);
        let base_contacts = std::mem::take(&mut world.islands[base_id as usize].contacts);
        let base_joints = std::mem::take(&mut world.islands[base_id as usize].joints);

        // Map from new island index to island id
        let mut island_ids: Vec<i32> = Vec::with_capacity(island_count);

        // Create new islands and reserve body/contact/joint arrays
        for i in 0..island_count {
            let new_island_id = create_island(world, AWAKE_SET);
            island_ids.push(new_island_id);

            // Reserve arrays to avoid wasteful growth
            let new_island = &mut world.islands[new_island_id as usize];
            new_island.bodies.reserve(component_body_counts[i] as usize);
            new_island
                .contacts
                .reserve(component_contact_counts[i] as usize);
            new_island
                .joints
                .reserve(component_joint_counts[i] as usize);
        }

        // Assign bodies to new islands
        for (i, &body_id) in base_body_ids.iter().enumerate() {
            let root = island_find_parent(&mut parents, i as i32);
            let new_island_id = island_ids[root_map[root as usize] as usize];

            let island_index = world.islands[new_island_id as usize].bodies.len() as i32;
            let body = &mut world.bodies[body_id as usize];
            body.island_id = new_island_id;
            body.island_index = island_index;

            world.islands[new_island_id as usize].bodies.push(body_id);
        }

        // Assign contacts to the island of their bodies
        for link in &base_contacts {
            // Static bodies don't have an island id.
            let island_id_a = world.bodies[link.body_id_a as usize].island_id;
            let target_island_id = if island_id_a != NULL_INDEX {
                island_id_a
            } else {
                world.bodies[link.body_id_b as usize].island_id
            };

            let island_index = world.islands[target_island_id as usize].contacts.len() as i32;
            let contact = &mut world.contacts[link.contact_id as usize];
            contact.island_id = target_island_id;
            contact.island_index = island_index;

            world.islands[target_island_id as usize]
                .contacts
                .push(*link);
        }

        // Assign joints to the island of their bodies
        for link in &base_joints {
            // Static bodies don't have an island id.
            let island_id_a = world.bodies[link.body_id_a as usize].island_id;
            let target_island_id = if island_id_a != NULL_INDEX {
                island_id_a
            } else {
                world.bodies[link.body_id_b as usize].island_id
            };

            let island_index = world.islands[target_island_id as usize].joints.len() as i32;
            let joint = &mut world.joints[link.joint_id as usize];
            joint.island_id = target_island_id;
            joint.island_index = island_index;

            world.islands[target_island_id as usize].joints.push(*link);
        }

        // Destroy the base island
        destroy_island(world, base_id);
    }
}

/// Split immediately when an API operation needs the new island IDs.
pub fn split_island(world: &mut World, base_id: i32) {
    let components = SplitInput::capture(world, base_id).compute();
    SplitInput::finish(world, base_id, components);
}
