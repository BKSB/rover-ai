mod webots_ffi;

use std::ffi::c_int;

const TIME_STEP_MS: u64 = 32;
/// Durée simulée minimale entre deux lignes affichées par la boucle.
const LOG_PERIOD_MS: u64 = 1000;
/// Arrondi au-dessus : jamais plus d'une ligne par `LOG_PERIOD_MS` simulée.
const STEPS_PER_LOG: u64 = LOG_PERIOD_MS.div_ceil(TIME_STEP_MS);
/// Valeur renvoyée par `wb_robot_step` quand Webots demande l'arrêt du contrôleur.
const WEBOTS_TERMINATION: c_int = -1;
const WHEEL_RADIUS_M: f64 = 0.02;
const ACCELERATION_M_S2: f64 = 0.45;
#[allow(clippy::approx_constant)]
const MAX_WHEEL_ANGULAR_SPEED_RAD_S: f64 = 6.28;
const MAX_SPEED_M_S: f64 = MAX_WHEEL_ANGULAR_SPEED_RAD_S * WHEEL_RADIUS_M;
const MS_PER_S: f64 = 1000.0;

const TRACK_WIDTH_M: f64 = 0.052;
const TURN_LINEAR_SPEED_M_S: f64 = 1.0;
/// > 0 = virage à gauche (voir `differential_wheel_speeds`).
const TURN_ANGULAR_SPEED_RAD_S: f64 = 1.0;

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

/// Vrai si `value` est finie et strictement positive (faux pour NaN, ±∞, 0 et négatifs).
fn is_finite_positive(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

/// Vitesse angulaire de la roue en rad/s, ou None si le rayon n'est pas fini et > 0.
// Dette : seul le rayon est validé, une vitesse linéaire NaN donne Some(NaN).
fn wheel_angular_velocity(linear_speed_m_s: f64, wheel_radius_m: f64) -> Option<f64> {
    if is_finite_positive(wheel_radius_m) {
        Some(linear_speed_m_s / wheel_radius_m)
    } else {
        None
    }
}

/// Vitesses linéaires (gauche, droite) en m/s d'un robot à entraînement différentiel,
/// ou None si l'entraxe n'est pas fini et > 0.
/// Convention : `angular_speed_rad_s` > 0 = rotation anti-horaire (virage à gauche).
fn differential_wheel_speeds(
    linear_speed_m_s: f64,
    angular_speed_rad_s: f64,
    track_width_m: f64,
) -> Option<(f64, f64)> {
    if !is_finite_positive(track_width_m) {
        return None;
    }
    let half_diff_m_s = angular_speed_rad_s * track_width_m / 2.0;
    Some((
        linear_speed_m_s - half_diff_m_s,
        linear_speed_m_s + half_diff_m_s,
    ))
}

/// Ramène les vitesses (gauche, droite) dans [-|max|, |max|] en les multipliant par
/// un même facteur : leur rapport, donc le rayon du virage, est conservé.
/// Renvoie (0.0, 0.0) si une valeur n'est pas finie ou si `max_rad_s` est NaN (arrêt par sécurité).
fn limit_wheel_speeds(left_rad_s: f64, right_rad_s: f64, max_rad_s: f64) -> (f64, f64) {
    if !left_rad_s.is_finite() || !right_rad_s.is_finite() || max_rad_s.is_nan() {
        return (0.0, 0.0);
    }
    let limit = max_rad_s.abs();
    let fastest = left_rad_s.abs().max(right_rad_s.abs());
    if fastest <= limit {
        return (left_rad_s, right_rad_s);
    }
    let scale = limit / fastest;
    (left_rad_s * scale, right_rad_s * scale)
}

/// Affiche la vitesse angulaire de chaque roue pour le virage de démonstration.
fn print_turn() {
    let Some((left_speed_m_s, right_speed_m_s)) = differential_wheel_speeds(
        TURN_LINEAR_SPEED_M_S,
        TURN_ANGULAR_SPEED_RAD_S,
        TRACK_WIDTH_M,
    ) else {
        println!(
            "virage ERREUR : vitesses des roues non calculables, entraxe invalide ({} m)",
            TRACK_WIDTH_M
        );
        return;
    };
    match (
        wheel_angular_velocity(left_speed_m_s, WHEEL_RADIUS_M),
        wheel_angular_velocity(right_speed_m_s, WHEEL_RADIUS_M),
    ) {
        (Some(left_rad_s), Some(right_rad_s)) => {
            let (left_rad_s, right_rad_s) =
                limit_wheel_speeds(left_rad_s, right_rad_s, MAX_WHEEL_ANGULAR_SPEED_RAD_S);
            println!("virage gauche {:.2} droite {:.2}", left_rad_s, right_rad_s);
        }
        _ => println!(
            "virage ERREUR : vitesse angulaire non calculable, rayon de roue invalide ({} m)",
            WHEEL_RADIUS_M
        ),
    }
}

fn main() {
    // Avant wb_robot_init : un échec ici ne laisse pas l'API Webots sans cleanup.
    let time_step_ms =
        c_int::try_from(TIME_STEP_MS).expect("TIME_STEP_MS doit tenir dans un c_int");

    // SAFETY : premier appel à l'API Webots, une seule fois, avant tout autre appel wb_*.
    unsafe { webots_ffi::wb_robot_init() };

    print_turn();

    let dt_s = ms_to_s(TIME_STEP_MS);
    let mut speed_m_s = 0.0;
    let mut step: u64 = 0;

    // SAFETY : appelé après wb_robot_init et avant wb_robot_cleanup, depuis un seul thread.
    while unsafe { webots_ffi::wb_robot_step(time_step_ms) } != WEBOTS_TERMINATION {
        step += 1;
        speed_m_s = next_speed(speed_m_s, ACCELERATION_M_S2, dt_s, MAX_SPEED_M_S);

        if !step.is_multiple_of(STEPS_PER_LOG) {
            continue;
        }
        let time_s = ms_to_s(step * TIME_STEP_MS);
        match wheel_angular_velocity(speed_m_s, WHEEL_RADIUS_M) {
            Some(angular_velocity_rad_s) => {
                println!("{} {:.2} {:.2}", step, time_s, angular_velocity_rad_s);
            }
            None => println!(
                "{} {:.2} ERREUR : vitesse angulaire non calculable, rayon de roue invalide ({} m)",
                step, time_s, WHEEL_RADIUS_M
            ),
        }
    }

    // SAFETY : dernier appel à l'API Webots, après wb_robot_init et une seule fois.
    unsafe { webots_ffi::wb_robot_cleanup() };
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

    const TRACK_WIDTH_M_TEST: f64 = 0.3;

    #[test]
    fn differential_wheel_speeds_straight_line_equal_speeds() {
        let (left, right) = differential_wheel_speeds(1.0, 0.0, TRACK_WIDTH_M_TEST)
            .expect("un entraxe valide doit donner Some");
        assert_close(1.0, left);
        assert_close(left, right);
    }
    #[test]
    fn differential_wheel_speeds_spin_in_place_opposite_speeds() {
        let (left, right) = differential_wheel_speeds(0.0, 2.0, TRACK_WIDTH_M_TEST)
            .expect("un entraxe valide doit donner Some");
        // ω · entraxe / 2 = 2.0 · 0.3 / 2 = 0.3 m/s
        assert_close(0.3, right);
        assert_close(-right, left);
    }
    #[test]
    fn differential_wheel_speeds_left_turn_right_wheel_faster() {
        // Convention : ω > 0 = rotation anti-horaire = virage à gauche.
        let (left, right) = differential_wheel_speeds(1.0, 1.0, TRACK_WIDTH_M_TEST)
            .expect("un entraxe valide doit donner Some");
        assert!(
            right > left,
            "droite {right} devrait dépasser gauche {left}"
        );
    }
    #[test]
    fn differential_wheel_speeds_invalid_track_width() {
        for track_width_m in [0.0, -0.3, f64::NAN, f64::INFINITY] {
            assert_eq!(
                None,
                differential_wheel_speeds(1.0, 1.0, track_width_m),
                "entraxe {track_width_m} devrait être refusé"
            );
        }
    }

    #[test]
    fn limit_wheel_speeds_within_limit_unchanged() {
        // Aucun calcul sous la limite : les valeurs sont renvoyées telles quelles.
        assert_eq!((1.0, -2.0), limit_wheel_speeds(1.0, -2.0, 3.0));
    }
    #[test]
    fn limit_wheel_speeds_saturated_keeps_ratio() {
        // La roue la plus rapide (8.0) est ramenée à 2.0, l'autre suit avec le même facteur.
        let (left, right) = limit_wheel_speeds(4.0, 8.0, 2.0);
        assert_close(2.0, right);
        assert_close(1.0, left);
    }
    #[test]
    fn limit_wheel_speeds_spin_in_place_symmetric() {
        let (left, right) = limit_wheel_speeds(-10.0, 10.0, 5.0);
        assert_close(-5.0, left);
        assert_close(5.0, right);
    }
    #[test]
    fn limit_wheel_speeds_invalid_input_stops() {
        let cases = [
            (f64::NAN, 1.0, 5.0),
            (1.0, f64::INFINITY, 5.0),
            (f64::NEG_INFINITY, 1.0, 5.0),
            (1.0, 1.0, f64::NAN),
        ];
        for (left, right, max) in cases {
            assert_eq!(
                (0.0, 0.0),
                limit_wheel_speeds(left, right, max),
                "({left}, {right}, max {max}) devrait arrêter le robot"
            );
        }
    }
}
