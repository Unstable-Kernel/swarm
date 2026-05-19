/// Predator-prey dynamics: pursuit, flee, kill ring, energy-based mutation.

pub struct PredatorParams {
    pub pursuit_force: f32,
    pub perception_radius: f32,
    pub kill_radius: f32,
    pub kill_cooldown: u32,
    pub energy_per_kill: f32,
}

impl Default for PredatorParams {
    fn default() -> Self {
        Self {
            pursuit_force: 0.05,
            perception_radius: 80.0,
            kill_radius: 8.0,
            kill_cooldown: 180,
            energy_per_kill: 50.0,
        }
    }
}

pub struct PreyParams {
    pub flee_force: f32,
    pub flee_radius: f32,
}

impl Default for PreyParams {
    fn default() -> Self {
        Self {
            flee_force: 0.05,
            flee_radius: 60.0,
        }
    }
}

/// Compute pursuit force toward the nearest target.
/// `target_dx_dy` is the wrapped delta to the closest prey.
pub fn pursuit_force(target_dx: f32, target_dy: f32, strength: f32) -> (f32, f32) {
    let d = (target_dx * target_dx + target_dy * target_dy).sqrt().max(1.0);
    (target_dx / d * strength, target_dy / d * strength)
}

/// Compute flee force away from a predator.
/// `predator_dx_dy` is the wrapped delta FROM the prey TO the predator (prey - predator).
pub fn flee_force(away_dx: f32, away_dy: f32, strength: f32) -> (f32, f32) {
    let d = (away_dx * away_dx + away_dy * away_dy).sqrt().max(1.0);
    (away_dx / d * strength, away_dy / d * strength)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pursuit_toward_target() {
        let (fx, fy) = pursuit_force(10.0, 0.0, 0.05);
        assert!(fx > 0.0);
        assert!(fy.abs() < 0.001);
    }

    #[test]
    fn flee_away_from_predator() {
        let (fx, fy) = flee_force(-10.0, 0.0, 0.05);
        assert!(fx < 0.0); // fleeing left (away from predator on right)
        assert!(fy.abs() < 0.001);
    }
}
