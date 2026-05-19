/// Reynolds boids flocking: separation, alignment, cohesion.

pub struct BoidsParams {
    pub perception_radius: f32,
    pub separation_radius: f32,
    pub max_speed: f32,
    pub max_force: f32,
    pub separation_weight: f32,
    pub alignment_weight: f32,
    pub cohesion_weight: f32,
}

impl Default for BoidsParams {
    fn default() -> Self {
        Self {
            perception_radius: 50.0,
            separation_radius: 20.0,
            max_speed: 2.0,
            max_force: 0.05,
            separation_weight: 1.5,
            alignment_weight: 1.0,
            cohesion_weight: 1.0,
        }
    }
}

/// Compute boids steering force for a single agent given neighbor data.
/// `neighbor_dx_dy` contains (dx, dy) relative positions (wrapped).
/// `neighbor_vels` contains (vx, vy) velocities of neighbors.
pub fn boids_steer(
    vel_x: f32,
    vel_y: f32,
    neighbor_dx_dy: &[(f32, f32)],
    neighbor_vels: &[(f32, f32)],
    params: &BoidsParams,
) -> (f32, f32) {
    if neighbor_dx_dy.is_empty() {
        return (0.0, 0.0);
    }

    let n = neighbor_dx_dy.len() as f32;
    let mut sep_x = 0.0f32;
    let mut sep_y = 0.0f32;
    let mut sep_count = 0u32;
    let mut align_x = 0.0f32;
    let mut align_y = 0.0f32;
    let mut coh_x = 0.0f32;
    let mut coh_y = 0.0f32;

    for (i, &(dx, dy)) in neighbor_dx_dy.iter().enumerate() {
        let dist = (dx * dx + dy * dy).sqrt();

        // Separation
        if dist < params.separation_radius && dist > 0.0 {
            sep_x -= dx / dist;
            sep_y -= dy / dist;
            sep_count += 1;
        }

        // Alignment
        align_x += neighbor_vels[i].0;
        align_y += neighbor_vels[i].1;

        // Cohesion
        coh_x += dx;
        coh_y += dy;
    }

    if sep_count > 0 {
        sep_x /= sep_count as f32;
        sep_y /= sep_count as f32;
    }
    align_x = align_x / n - vel_x;
    align_y = align_y / n - vel_y;
    coh_x /= n;
    coh_y /= n;

    let fx = sep_x * params.separation_weight
        + align_x * params.alignment_weight
        + coh_x * params.cohesion_weight;
    let fy = sep_y * params.separation_weight
        + align_y * params.alignment_weight
        + coh_y * params.cohesion_weight;

    // Clamp to max_force
    let mag = (fx * fx + fy * fy).sqrt();
    if mag > params.max_force {
        (fx / mag * params.max_force, fy / mag * params.max_force)
    } else {
        (fx, fy)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_neighbors_no_force() {
        let (fx, fy) = boids_steer(1.0, 0.0, &[], &[], &BoidsParams::default());
        assert_eq!(fx, 0.0);
        assert_eq!(fy, 0.0);
    }

    #[test]
    fn close_neighbor_produces_separation() {
        // Use only separation weight to isolate the force
        let params = BoidsParams {
            separation_weight: 1.5,
            alignment_weight: 0.0,
            cohesion_weight: 0.0,
            ..BoidsParams::default()
        };
        let neighbors = vec![(5.0, 0.0)];
        let vels = vec![(1.0, 0.0)];
        let (fx, _fy) = boids_steer(1.0, 0.0, &neighbors, &vels, &params);
        assert!(fx < 0.0); // pushes away from neighbor on the right
    }
}
