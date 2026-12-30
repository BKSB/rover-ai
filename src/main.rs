mod command;
mod dispatcher;
mod executor;
mod protocol;
mod server;
mod webots_ffi;

use std::ffi::{CStr, c_int};
use std::process::ExitCode;

use command::InterruptReason;
use dispatcher::Dispatcher;
use serde::Serialize;
use server::Request;
use webots_ffi::WbDeviceTag;

const TIME_STEP_MS: u64 = 32;
/// Durée simulée minimale entre deux lignes affichées par la boucle.
const LOG_PERIOD_MS: u64 = 1000;
/// Arrondi au-dessus : jamais plus d'une ligne par `LOG_PERIOD_MS` simulée.
const STEPS_PER_LOG: u64 = LOG_PERIOD_MS.div_ceil(TIME_STEP_MS);
/// Valeur renvoyée par `wb_robot_step` quand Webots demande l'arrêt du contrôleur.
const WEBOTS_TERMINATION: c_int = -1;
/// Valeur renvoyée par `wb_robot_get_device` quand aucun périphérique ne porte ce nom.
const WEBOTS_DEVICE_NOT_FOUND: WbDeviceTag = 0;
const LEFT_MOTOR_NAME: &CStr = c"left wheel motor";
const RIGHT_MOTOR_NAME: &CStr = c"right wheel motor";
/// Capteurs infrarouges avant de l'e-puck, à environ 17° de part et d'autre de l'axe.
const RIGHT_SENSOR_NAME: &CStr = c"ps0";
const LEFT_SENSOR_NAME: &CStr = c"ps7";
const WHEEL_RADIUS_M: f64 = 0.02;
#[allow(clippy::approx_constant)]
const MAX_WHEEL_ANGULAR_SPEED_RAD_S: f64 = 6.28;
/// Vitesse de roue la plus élevée mesurée sans patinage en rotation sur place dans Webots.
/// À 4 rad/s, le robot tourne déjà de moins de la moitié de l'angle commandé.
const MAX_GRIP_WHEEL_SPEED_RAD_S: f64 = 2.55;
const MAX_SPEED_M_S: f64 = MAX_WHEEL_ANGULAR_SPEED_RAD_S * WHEEL_RADIUS_M;
const MS_PER_S: f64 = 1000.0;
/// Lecture de ps0 ou ps7 à partir de laquelle il y a un obstacle.
/// Mesuré face au mur de l'arène : 67 ± 4 sans obstacle (max 80), environ 115 à 3 cm du corps.
const OBSTACLE_THRESHOLD: f64 = 100.0;

/// Entraxe effectif, mesuré en rotation sur place dans Webots. L'entraxe mécanique est
/// 0.052 m, mais avec cette valeur le robot ne tourne que de 166° au lieu de 180°.
const TRACK_WIDTH_M: f64 = 0.0566;

const fn ms_to_s(ms: u64) -> f64 {
    ms as f64 / MS_PER_S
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

/// Vitesses angulaires (gauche, droite) des roues de l'e-puck en rad/s, sans limite,
/// ou None si le rayon des roues ou l'entraxe est invalide.
fn wheel_angular_speeds(linear_speed_m_s: f64, angular_speed_rad_s: f64) -> Option<(f64, f64)> {
    let (left_m_s, right_m_s) =
        differential_wheel_speeds(linear_speed_m_s, angular_speed_rad_s, TRACK_WIDTH_M)?;
    Some((
        wheel_angular_velocity(left_m_s, WHEEL_RADIUS_M)?,
        wheel_angular_velocity(right_m_s, WHEEL_RADIUS_M)?,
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

/// Verdict de la règle de sécurité sur les lectures des capteurs avant.
/// L'agent reçoit le même, dans `RobotState` : il ne peut pas contredire le garde-fou.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
enum SafetyVerdict {
    Clear,
    ObstacleAhead,
    InvalidReading,
}

/// Règle de sécurité : obstacle dès qu'une lecture atteint `threshold` (plus c'est proche,
/// plus la lecture est grande). Une lecture non finie ou un seuil NaN l'emporte sur tout le
/// reste : un robot à moitié aveugle ne doit pas bouger.
fn safety_verdict(readings: [f64; 2], threshold: f64) -> SafetyVerdict {
    if threshold.is_nan() || readings.iter().any(|reading| !reading.is_finite()) {
        SafetyVerdict::InvalidReading
    } else if readings.iter().any(|&reading| reading >= threshold) {
        SafetyVerdict::ObstacleAhead
    } else {
        SafetyVerdict::Clear
    }
}

/// Cause d'interruption à annoncer à l'agent quand le garde-fou corrige pour ce verdict.
fn interrupt_reason(verdict: SafetyVerdict) -> Option<InterruptReason> {
    match verdict {
        SafetyVerdict::Clear => None,
        SafetyVerdict::ObstacleAhead => Some(InterruptReason::ObstacleAhead),
        SafetyVerdict::InvalidReading => Some(InterruptReason::InvalidReading),
    }
}

/// Garde-fou, dernier filtre avant les moteurs : ne dépend pas de la décision en amont.
/// Devant un obstacle, retire la marche avant et garde la rotation, pour que le robot puisse
/// se dégager. Lecture invalide : arrêt complet.
/// Ne fait jamais dépasser à une roue la plus grande des deux vitesses reçues, donc peut
/// s'appliquer après `limit_wheel_speeds`, qui garantit des valeurs finies.
fn guard_wheel_speeds(left_rad_s: f64, right_rad_s: f64, verdict: SafetyVerdict) -> (f64, f64) {
    let forward_rad_s = (left_rad_s + right_rad_s) / 2.0;
    match verdict {
        SafetyVerdict::InvalidReading => (0.0, 0.0),
        SafetyVerdict::ObstacleAhead if forward_rad_s > 0.0 => {
            (left_rad_s - forward_rad_s, right_rad_s - forward_rad_s)
        }
        SafetyVerdict::ObstacleAhead | SafetyVerdict::Clear => (left_rad_s, right_rad_s),
    }
}

/// Identifiant du périphérique `name`, ou None s'il est introuvable.
///
/// # Safety
/// À appeler après `wb_robot_init` et avant `wb_robot_cleanup`, depuis un seul thread.
unsafe fn find_device(name: &CStr) -> Option<WbDeviceTag> {
    // SAFETY : contrat de cette fonction ; `name` est une chaîne C valide pendant l'appel.
    let tag = unsafe { webots_ffi::wb_robot_get_device(name.as_ptr()) };
    (tag != WEBOTS_DEVICE_NOT_FOUND).then_some(tag)
}

/// Moteurs des deux roues, pilotés en vitesse.
struct WheelMotors {
    left: WbDeviceTag,
    right: WbDeviceTag,
}

impl WheelMotors {
    /// Récupère les deux moteurs, à l'arrêt et en mode vitesse, ou None si l'un est introuvable.
    ///
    /// # Safety
    /// À appeler après `wb_robot_init` et avant `wb_robot_cleanup`, depuis un seul thread.
    unsafe fn init() -> Option<Self> {
        // SAFETY : contrat de cette fonction.
        let (left, right) = unsafe {
            (
                find_device(LEFT_MOTOR_NAME)?,
                find_device(RIGHT_MOTOR_NAME)?,
            )
        };
        // SAFETY : contrat de cette fonction ; `find_device` garantit deux identifiants valides.
        unsafe {
            // Une position cible infinie n'est jamais atteinte : seule la vitesse compte.
            webots_ffi::wb_motor_set_position(left, f64::INFINITY);
            webots_ffi::wb_motor_set_position(right, f64::INFINITY);
        }
        let motors = Self { left, right };
        // Sans cette consigne, la vitesse par défaut est maxVelocity : départ à pleine vitesse.
        // SAFETY : contrat de cette fonction.
        unsafe { motors.set_velocities(0.0, 0.0) };
        Some(motors)
    }

    /// Commande la vitesse de chaque roue, appliquée au prochain `wb_robot_step`.
    ///
    /// # Safety
    /// À appeler après `wb_robot_init` et avant `wb_robot_cleanup`, depuis un seul thread.
    unsafe fn set_velocities(&self, left_rad_s: f64, right_rad_s: f64) {
        // SAFETY : contrat de cette fonction ; `init` garantit deux identifiants valides.
        unsafe {
            webots_ffi::wb_motor_set_velocity(self.left, left_rad_s);
            webots_ffi::wb_motor_set_velocity(self.right, right_rad_s);
        }
    }
}

/// Capteurs de distance avant, activés.
struct FrontSensors {
    right: WbDeviceTag,
    left: WbDeviceTag,
}

impl FrontSensors {
    /// Récupère et active les deux capteurs, ou None si l'un est introuvable.
    /// Les lectures sont valides à partir du premier `wb_robot_step`.
    ///
    /// # Safety
    /// À appeler après `wb_robot_init` et avant `wb_robot_cleanup`, depuis un seul thread.
    unsafe fn init(sampling_period_ms: c_int) -> Option<Self> {
        // SAFETY : contrat de cette fonction.
        let (right, left) = unsafe {
            (
                find_device(RIGHT_SENSOR_NAME)?,
                find_device(LEFT_SENSOR_NAME)?,
            )
        };
        // SAFETY : contrat de cette fonction ; `find_device` garantit deux identifiants valides.
        unsafe {
            webots_ffi::wb_distance_sensor_enable(right, sampling_period_ms);
            webots_ffi::wb_distance_sensor_enable(left, sampling_period_ms);
        }
        Some(Self { right, left })
    }

    /// Dernières lectures [droite (ps0), gauche (ps7)], sans unité : plus c'est proche, plus c'est grand.
    ///
    /// # Safety
    /// À appeler après `wb_robot_init` et avant `wb_robot_cleanup`, depuis un seul thread.
    unsafe fn read(&self) -> [f64; 2] {
        // SAFETY : contrat de cette fonction ; `init` garantit deux capteurs valides et activés.
        unsafe {
            [
                webots_ffi::wb_distance_sensor_get_value(self.right),
                webots_ffi::wb_distance_sensor_get_value(self.left),
            ]
        }
    }
}

fn main() -> ExitCode {
    // Avant wb_robot_init : un échec ici ne laisse pas l'API Webots sans cleanup.
    let time_step_ms =
        c_int::try_from(TIME_STEP_MS).expect("TIME_STEP_MS doit tenir dans un c_int");

    // SAFETY : premier appel à l'API Webots, une seule fois, avant tout autre appel wb_*.
    unsafe { webots_ffi::wb_robot_init() };

    // SAFETY : appelés après wb_robot_init et avant wb_robot_cleanup, depuis un seul thread.
    let devices = unsafe { (WheelMotors::init(), FrontSensors::init(time_step_ms)) };
    let (Some(motors), Some(sensors)) = devices else {
        eprintln!(
            "ERREUR : {:?}, {:?}, {:?} et {:?} requis, au moins un est introuvable",
            LEFT_MOTOR_NAME, RIGHT_MOTOR_NAME, RIGHT_SENSOR_NAME, LEFT_SENSOR_NAME
        );
        // SAFETY : dernier appel à l'API Webots, le programme se termine juste après.
        unsafe { webots_ffi::wb_robot_cleanup() };
        return ExitCode::FAILURE;
    };

    // Seulement une fois le robot prêt : wb_robot_init peut attendre longtemps. Ouvert plus tôt, le
    // port accepterait des commandes sans y répondre, et le robot les exécuterait bien plus tard.
    let requests = match server::start() {
        Ok(requests) => requests,
        Err(error) => {
            eprintln!("ERREUR : serveur de commandes impossible à démarrer : {error}");
            // SAFETY : dernier appel à l'API Webots, le programme se termine juste après.
            unsafe { webots_ffi::wb_robot_cleanup() };
            return ExitCode::FAILURE;
        }
    };

    let mut dispatcher = Dispatcher::new();
    let mut guard_correction = None;
    let mut step: u64 = 0;

    // SAFETY : appelé après wb_robot_init et avant wb_robot_cleanup, depuis un seul thread.
    while unsafe { webots_ffi::wb_robot_step(time_step_ms) } != WEBOTS_TERMINATION {
        step += 1;
        let time_s = ms_to_s(step * TIME_STEP_MS);

        // SAFETY : appelé après wb_robot_step et avant wb_robot_cleanup, depuis un seul thread.
        let readings = unsafe { sensors.read() };
        let [ps0, ps7] = readings;
        let verdict = safety_verdict(readings, OBSTACLE_THRESHOLD);

        // Un seul message par pas, même si d'autres attendent : la durée d'un pas reste bornée, et
        // chaque commande agit pendant au moins un pas avant que la suivante soit examinée.
        // En contrepartie, un `Stop` attend un pas (32 ms) par message arrivé avant lui.
        // `try_recv` n'attend pas : sans message, la boucle continue.
        let mut reply_on_receipt = None;
        if let Ok(Request { client, message }) = requests.try_recv() {
            println!("{step} {time_s:.2} REÇU : {message:?}");
            reply_on_receipt = dispatcher.receive(client, message, verdict);
        }
        let ((linear_speed_m_s, angular_speed_rad_s), reply) =
            dispatcher.next_step(guard_correction);
        for (client, message) in [reply_on_receipt, reply].into_iter().flatten() {
            println!("{step} {time_s:.2} RÉSULTAT : {message:?}");
            if let Err(error) = client.send(&message) {
                println!("{step} {time_s:.2} CLIENT : réponse non envoyée : {error}");
            }
        }

        // La limite absorbe l'arrondi : à pleine vitesse, le calcul donne 6.280000000000001 rad/s,
        // juste au-dessus du maxVelocity des moteurs (6.28).
        let requested_rad_s = wheel_angular_speeds(linear_speed_m_s, angular_speed_rad_s)
            .map(|(left, right)| limit_wheel_speeds(left, right, MAX_WHEEL_ANGULAR_SPEED_RAD_S));
        let wheel_speeds_rad_s =
            requested_rad_s.map(|(left, right)| guard_wheel_speeds(left, right, verdict));

        let guard_is_active = wheel_speeds_rad_s != requested_rad_s;
        guard_correction = None;
        if guard_is_active {
            // L'exécuteur l'apprend au pas suivant et interrompt la commande.
            guard_correction = interrupt_reason(verdict);
            println!(
                "{} {:.2} GARDE-FOU : {:?} (ps0 = {:.1}, ps7 = {:.1})",
                step, time_s, verdict, ps0, ps7
            );
        }

        let (left_rad_s, right_rad_s) = wheel_speeds_rad_s.unwrap_or((0.0, 0.0));
        // SAFETY : appelé après wb_robot_init et avant wb_robot_cleanup, depuis un seul thread.
        unsafe { motors.set_velocities(left_rad_s, right_rad_s) };

        if !step.is_multiple_of(STEPS_PER_LOG) {
            continue;
        }
        match wheel_speeds_rad_s {
            Some((left_rad_s, right_rad_s)) => println!(
                "{} {:.2} gauche {:.2} droite {:.2} (ps0 = {:.1}, ps7 = {:.1})",
                step, time_s, left_rad_s, right_rad_s, ps0, ps7
            ),
            None => println!(
                "{} {:.2} ERREUR : vitesses des roues non calculables (rayon {} m, entraxe {} m)",
                step, time_s, WHEEL_RADIUS_M, TRACK_WIDTH_M
            ),
        }
    }

    // SAFETY : dernier appel à l'API Webots, après wb_robot_init et une seule fois.
    unsafe { webots_ffi::wb_robot_cleanup() };
    ExitCode::SUCCESS
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Tolérance pour comparer des vitesses (m/s, rad/s) issues d'un calcul.
    /// 1e-9 est très au-dessus de l'erreur d'arrondi des f64 sur ces ordres de
    /// grandeur (0 à quelques dizaines), et très en dessous de toute précision
    /// physique utile pour un rover.
    const SPEED_TOLERANCE: f64 = 1e-9;

    pub(crate) fn assert_close(expected: f64, actual: f64) {
        assert!(
            (expected - actual).abs() < SPEED_TOLERANCE,
            "attendu {expected}, obtenu {actual} (tolérance {SPEED_TOLERANCE})"
        );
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

    #[test]
    fn wheel_angular_speeds_straight_line_reaches_max_wheel_speed() {
        let (left, right) =
            wheel_angular_speeds(MAX_SPEED_M_S, 0.0).expect("la géométrie du robot est valide");
        assert_close(MAX_WHEEL_ANGULAR_SPEED_RAD_S, left);
        assert_close(MAX_WHEEL_ANGULAR_SPEED_RAD_S, right);
    }
    const THRESHOLD_TEST: f64 = 100.0;
    const FAR: f64 = 67.0;
    const NEAR: f64 = 150.0;

    #[test]
    fn safety_verdict_no_obstacle_is_clear() {
        assert_eq!(
            SafetyVerdict::Clear,
            safety_verdict([FAR, FAR], THRESHOLD_TEST)
        );
    }
    #[test]
    fn safety_verdict_one_near_reading_is_enough() {
        for readings in [[NEAR, NEAR], [NEAR, FAR], [FAR, NEAR]] {
            assert_eq!(
                SafetyVerdict::ObstacleAhead,
                safety_verdict(readings, THRESHOLD_TEST),
                "{readings:?} devrait signaler un obstacle"
            );
        }
    }
    #[test]
    fn safety_verdict_reading_equal_to_threshold_is_obstacle() {
        assert_eq!(
            SafetyVerdict::ObstacleAhead,
            safety_verdict([FAR, THRESHOLD_TEST], THRESHOLD_TEST)
        );
    }
    #[test]
    fn safety_verdict_non_finite_reading_is_invalid() {
        // [NAN, NEAR] : la lecture invalide l'emporte sur l'obstacle vu de l'autre côté.
        for readings in [
            [f64::NAN, FAR],
            [FAR, f64::NAN],
            [f64::NAN, NEAR],
            [f64::NAN, f64::NAN],
            [f64::INFINITY, FAR],
            [FAR, f64::NEG_INFINITY],
        ] {
            assert_eq!(
                SafetyVerdict::InvalidReading,
                safety_verdict(readings, THRESHOLD_TEST),
                "{readings:?} devrait être invalide"
            );
        }
    }
    #[test]
    fn safety_verdict_nan_threshold_is_invalid() {
        assert_eq!(
            SafetyVerdict::InvalidReading,
            safety_verdict([FAR, FAR], f64::NAN)
        );
    }

    #[test]
    fn interrupt_reason_reports_what_guard_reacts_to() {
        for (verdict, reason) in [
            (SafetyVerdict::Clear, None),
            (
                SafetyVerdict::ObstacleAhead,
                Some(InterruptReason::ObstacleAhead),
            ),
            (
                SafetyVerdict::InvalidReading,
                Some(InterruptReason::InvalidReading),
            ),
        ] {
            assert_eq!(reason, interrupt_reason(verdict));
        }
    }

    #[test]
    fn guard_wheel_speeds_clear_changes_nothing() {
        for (left, right) in [(6.0, 6.0), (1.0, 3.0), (-2.0, 2.0), (-4.0, -4.0)] {
            assert_eq!(
                (left, right),
                guard_wheel_speeds(left, right, SafetyVerdict::Clear)
            );
        }
    }
    #[test]
    fn guard_wheel_speeds_obstacle_overrides_forward_command() {
        // Décision en amont mauvaise : elle demande d'avancer face à un obstacle.
        let (left, right) = guard_wheel_speeds(6.0, 6.0, SafetyVerdict::ObstacleAhead);
        assert_close(0.0, left);
        assert_close(0.0, right);
    }
    #[test]
    fn guard_wheel_speeds_obstacle_keeps_rotation_of_curve() {
        // Marche avant (1 + 3) / 2 = 2 retirée, écart entre les roues conservé.
        let (left, right) = guard_wheel_speeds(1.0, 3.0, SafetyVerdict::ObstacleAhead);
        assert_close(-1.0, left);
        assert_close(1.0, right);
    }
    #[test]
    fn guard_wheel_speeds_obstacle_allows_spin_and_reverse() {
        for (left, right) in [(-2.0, 2.0), (2.0, -2.0), (-4.0, -4.0), (-3.0, 1.0)] {
            assert_eq!(
                (left, right),
                guard_wheel_speeds(left, right, SafetyVerdict::ObstacleAhead)
            );
        }
    }
    #[test]
    fn spin_in_place_facing_obstacle_is_not_corrected() {
        for angular_speed_rad_s in [0.3, 1.56, -1.56, 10.0] {
            let (left, right) = wheel_angular_speeds(0.0, angular_speed_rad_s)
                .expect("la géométrie du robot est valide");
            let (left, right) = limit_wheel_speeds(left, right, MAX_WHEEL_ANGULAR_SPEED_RAD_S);
            assert_eq!(
                (left, right),
                guard_wheel_speeds(left, right, SafetyVerdict::ObstacleAhead),
                "{angular_speed_rad_s} rad/s"
            );
        }
    }
    #[test]
    fn guard_wheel_speeds_invalid_reading_stops_everything() {
        for (left, right) in [(6.0, 6.0), (-2.0, 2.0), (-4.0, -4.0)] {
            assert_eq!(
                (0.0, 0.0),
                guard_wheel_speeds(left, right, SafetyVerdict::InvalidReading),
                "({left}, {right}) devrait être arrêté"
            );
        }
    }
    #[test]
    fn guard_wheel_speeds_obstacle_never_forward_nor_above_limit() {
        let max = MAX_WHEEL_ANGULAR_SPEED_RAD_S;
        let commands = [-max, -max / 2.0, 0.0, max / 3.0, max];
        for left in commands {
            for right in commands {
                let (safe_left, safe_right) =
                    guard_wheel_speeds(left, right, SafetyVerdict::ObstacleAhead);
                assert!(
                    safe_left + safe_right <= SPEED_TOLERANCE,
                    "({left}, {right}) fait encore avancer : ({safe_left}, {safe_right})"
                );
                assert!(
                    safe_left.abs().max(safe_right.abs()) <= max + SPEED_TOLERANCE,
                    "({left}, {right}) dépasse la limite : ({safe_left}, {safe_right})"
                );
            }
        }
    }
}
