const TIME_STEP_MS: u64 = 32;
const STEP_COUNT: u64 = 10;
const WHEEL_RADIUS_M: f64 = 0.05;
const ACCELERATION_M_S2: f64 = 8.0;
const MAX_SPEED_M_S: f64 = 2.0;
const MS_PER_S: f64 = 1000.0;

fn ms_to_s(ms: u64) -> f64 {
    ms as f64 / MS_PER_S
}

/// Limite la vitesse à l'intervalle [-|max|, |max|].
/// Renvoie 0.0 si l'une des valeurs est NaN (arrêt par sécurité).
fn clamp_speed(speed_m_s: f64, max_speed_m_s: f64) -> f64 {
    if speed_m_s.is_nan() || max_speed_m_s.is_nan() {
        return 0.0;
    }
    let limit = max_speed_m_s.abs();
    speed_m_s.clamp(-limit, limit)
}

/// Vitesse après un pas d'accélération, limitée à `max_speed_m_s`.
// Dette : quatre f64 à la suite, une inversion d'arguments passe à la compilation.
// À traiter en Phase 2 avec des structs et des types dédiés.
fn next_speed(speed_m_s: f64, acceleration_m_s2: f64, dt_s: f64, max_speed_m_s: f64) -> f64 {
    clamp_speed(speed_m_s + acceleration_m_s2 * dt_s, max_speed_m_s)
}

/// Vitesse angulaire de la roue en rad/s, ou None si le rayon n'est pas fini et > 0.
// Dette : seul le rayon est validé, une vitesse linéaire NaN donne Some(NaN).
fn wheel_angular_velocity(linear_speed_m_s: f64, wheel_radius_m: f64) -> Option<f64> {
    if wheel_radius_m.is_finite() && wheel_radius_m > 0.0 {
        Some(linear_speed_m_s / wheel_radius_m)
    } else {
        None
    }
}

fn main() {
    let dt_s = ms_to_s(TIME_STEP_MS);
    let mut speed_m_s = 0.0;

    for step in 1..=STEP_COUNT {
        speed_m_s = next_speed(speed_m_s, ACCELERATION_M_S2, dt_s, MAX_SPEED_M_S);
        let time_s = ms_to_s(step * TIME_STEP_MS);
        match wheel_angular_velocity(speed_m_s, WHEEL_RADIUS_M) {
            Some(angular_velocity_rad_s) => {
                println!("{} {:.2} {:.2}", step, time_s, angular_velocity_rad_s)
            }
            None => println!(
                "{} {:.2} ERREUR : vitesse angulaire non calculable, rayon de roue invalide ({} m)",
                step, time_s, WHEEL_RADIUS_M
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Tolérance pour comparer des vitesses (m/s, rad/s) issues d'un calcul.
    /// 1e-9 est très au-dessus de l'erreur d'arrondi des f64 sur ces ordres de
    /// grandeur (0 à quelques dizaines), et très en dessous de toute précision
    /// physique utile pour un rover.
    const SPEED_TOLERANCE: f64 = 1e-9;

    fn assert_close(expected: f64, actual: f64) {
        assert!(
            (expected - actual).abs() < SPEED_TOLERANCE,
            "attendu {expected}, obtenu {actual} (tolérance {SPEED_TOLERANCE})"
        );
    }

    #[test]
    fn clamp_speed_under_max() {
        let speed = 2.0;
        let max_speed: f64 = 5.0;
        assert_eq!(speed, clamp_speed(speed, max_speed));
    }

    #[test]
    fn clamp_speed_above_max() {
        let speed = 4.0;
        let max_speed: f64 = 3.0;
        assert_eq!(max_speed, clamp_speed(speed, max_speed));
    }

    #[test]
    fn clamp_speed_eq_max() {
        let speed = 4.0;
        let max_speed: f64 = 4.0;
        assert_eq!(max_speed, clamp_speed(speed, max_speed));
    }

    #[test]
    fn clamp_speed_negative_below_min() {
        let speed = -5.0;
        let max_speed: f64 = 2.0;
        let expected_speed: f64 = -2.0;
        assert_eq!(expected_speed, clamp_speed(speed, max_speed));
    }
    #[test]
    fn clamp_speed_negative_within_limit() {
        let speed = -2.0;
        let max_speed: f64 = 4.0;
        assert_eq!(speed, clamp_speed(speed, max_speed));
    }
    #[test]
    fn clamp_speed_nan() {
        let speed = f64::NAN;
        let max_speed: f64 = 4.0;
        assert_eq!(0.0, clamp_speed(speed, max_speed));
    }
    #[test]
    fn clamp_speed_negative_max_speed() {
        // Un max négatif est traité comme sa valeur absolue : -3.0 → [-3.0, 3.0]
        let max_speed: f64 = -3.0;
        assert_eq!(3.0, clamp_speed(5.0, max_speed));
        assert_eq!(-3.0, clamp_speed(-5.0, max_speed));
        assert_eq!(1.0, clamp_speed(1.0, max_speed));
    }
    #[test]
    fn clamp_speed_nan_max_speed() {
        let speed = 2.0;
        let max_speed = f64::NAN;
        assert_eq!(0.0, clamp_speed(speed, max_speed));
    }
    #[test]
    fn next_speed_accelerates_then_saturates() {
        // Valeur calculée (multiplication par 0.05) : comparaison avec tolérance.
        assert_close(0.5, next_speed(0.0, 10.0, 0.05, 2.0));
        // Valeur saturée : copie exacte de la borne, l'égalité stricte est correcte.
        assert_eq!(2.0, next_speed(1.9, 10.0, 0.05, 2.0));
    }
    #[test]
    fn wheel_angular_velocity_valid_radius() {
        let linear_speed = 0.5;
        let wheel_radius: f64 = 0.05;
        let angular_velocity: f64 = 10.0;

        let result = wheel_angular_velocity(linear_speed, wheel_radius)
            .expect("un rayon valide doit donner Some");
        assert_close(angular_velocity, result);
    }
    #[test]
    fn wheel_angular_velocity_zero_radius() {
        assert_eq!(None, wheel_angular_velocity(0.5, 0.0));
    }
    #[test]
    fn wheel_angular_velocity_negative_radius() {
        assert_eq!(None, wheel_angular_velocity(0.5, -0.05));
    }
    #[test]
    fn wheel_angular_velocity_nan_radius() {
        assert_eq!(None, wheel_angular_velocity(0.5, f64::NAN));
    }
    #[test]
    fn wheel_angular_velocity_infinite_radius() {
        assert_eq!(None, wheel_angular_velocity(0.5, f64::INFINITY));
    }
}
