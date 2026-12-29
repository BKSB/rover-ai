//! Commandes de haut niveau et leur validation, avant toute conversion en vitesses de roues.

use serde::{Deserialize, Serialize};

use crate::{
    MAX_GRIP_WHEEL_SPEED_RAD_S, MAX_SPEED_M_S, TIME_STEP_MS, TRACK_WIDTH_M, WHEEL_RADIUS_M,
};

/// Rotation la plus rapide que le robot exécute fidèlement : au-delà, les roues patinent
/// et il tourne moins que demandé.
/// Ce plafond est volontairement plus bas que celui de la ligne droite, `MAX_SPEED_M_S`, fixé
/// par les moteurs : à cette vitesse, le robot avance sans patiner (mesuré dans Webots).
const MAX_ANGULAR_SPEED_RAD_S: f64 =
    2.0 * MAX_GRIP_WHEEL_SPEED_RAD_S * WHEEL_RADIUS_M / TRACK_WIDTH_M;

/// Un pas de simulation : la boucle ne peut pas exécuter moins.
const MIN_DURATION_MS: u64 = TIME_STEP_MS;
/// Temps maximal pendant lequel le robot roule si l'agent se tait. Assez long pour un tour
/// complet (3.5 s à la rotation maximale), assez court pour avancer d'environ 0.5 m au plus,
/// la moitié de l'arène.
const MAX_DURATION_MS: u64 = 4000;

/// Ce qu'on demande au robot de faire.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum Command {
    /// Avance (`linear_speed_m_s` > 0) ou recule, en tournant à gauche si
    /// `angular_speed_rad_s` > 0. Le robot s'arrête seul après `duration_ms`, arrondie au pas
    /// de simulation le plus proche.
    Move {
        linear_speed_m_s: f64,
        angular_speed_rad_s: f64,
        duration_ms: u64,
    },
    Stop,
}

/// Cause du refus d'une commande. Les limites portent sur la valeur absolue de la vitesse.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "reason", rename_all = "snake_case")]
pub enum RejectReason {
    LinearSpeedNotFinite,
    AngularSpeedNotFinite,
    /// `max_m_s` dépend de la rotation demandée : plus le robot tourne vite, plus elle est basse.
    LinearSpeedTooHigh {
        max_m_s: f64,
    },
    AngularSpeedTooHigh {
        max_rad_s: f64,
    },
    DurationTooShort {
        min_ms: u64,
    },
    DurationTooLong {
        max_ms: u64,
    },
    /// Un déplacement est déjà en cours : attendre sa fin, ou envoyer `Stop` d'abord.
    AlreadyMoving {
        remaining_ms: u64,
    },
    /// Le message n'a pas pu être lu, donc aucune commande n'a été examinée.
    InvalidMessage {
        detail: String,
    },
}

/// Ce qui a mis fin à une commande avant son terme.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum InterruptReason {
    ObstacleAhead,
    InvalidReading,
    StopRequested,
}

/// Fin d'une commande : chaque commande reçue en produit exactement une.
/// `executed_ms` est la durée réellement exécutée, un multiple du pas de simulation.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum CommandOutcome {
    Completed {
        executed_ms: u64,
    },
    Interrupted {
        reason: InterruptReason,
        executed_ms: u64,
    },
    Rejected(RejectReason),
}

/// Vitesse linéaire au-delà de laquelle la roue extérieure au virage dépasserait la vitesse
/// maximale de son moteur.
fn max_linear_speed_m_s(angular_speed_rad_s: f64) -> f64 {
    MAX_SPEED_M_S - angular_speed_rad_s.abs() * TRACK_WIDTH_M / 2.0
}

/// Renvoie la commande telle quelle si le robot peut l'exécuter fidèlement, sinon la première
/// cause de refus. Ne corrige jamais une commande.
/// Limite connue : un virage rapide et serré (linéaire · angulaire au-delà d'environ
/// 0.05 m/s²) est accepté, mais le robot patine et tourne moins que demandé.
pub fn validate_command(command: Command) -> Result<Command, RejectReason> {
    match command {
        Command::Stop => {}
        Command::Move {
            linear_speed_m_s,
            angular_speed_rad_s,
            duration_ms,
        } => {
            if !linear_speed_m_s.is_finite() {
                return Err(RejectReason::LinearSpeedNotFinite);
            }
            if !angular_speed_rad_s.is_finite() {
                return Err(RejectReason::AngularSpeedNotFinite);
            }
            // La rotation d'abord : la limite linéaire n'a de sens que si elle est permise.
            if angular_speed_rad_s.abs() > MAX_ANGULAR_SPEED_RAD_S {
                return Err(RejectReason::AngularSpeedTooHigh {
                    max_rad_s: MAX_ANGULAR_SPEED_RAD_S,
                });
            }
            let max_m_s = max_linear_speed_m_s(angular_speed_rad_s);
            if linear_speed_m_s.abs() > max_m_s {
                return Err(RejectReason::LinearSpeedTooHigh { max_m_s });
            }
            if duration_ms < MIN_DURATION_MS {
                return Err(RejectReason::DurationTooShort {
                    min_ms: MIN_DURATION_MS,
                });
            }
            if duration_ms > MAX_DURATION_MS {
                return Err(RejectReason::DurationTooLong {
                    max_ms: MAX_DURATION_MS,
                });
            }
        }
    }
    Ok(command)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::assert_close;

    fn move_at(linear_speed_m_s: f64, angular_speed_rad_s: f64) -> Command {
        Command::Move {
            linear_speed_m_s,
            angular_speed_rad_s,
            duration_ms: 1000,
        }
    }

    fn move_during(duration_ms: u64) -> Command {
        Command::Move {
            linear_speed_m_s: 0.05,
            angular_speed_rad_s: 0.0,
            duration_ms,
        }
    }

    #[track_caller]
    fn assert_accepted(command: Command) {
        assert_eq!(Ok(command), validate_command(command));
    }

    #[track_caller]
    fn assert_rejected(reason: RejectReason, command: Command) {
        assert_eq!(Err(reason), validate_command(command));
    }

    #[test]
    fn valid_commands_are_returned_unchanged() {
        assert_accepted(move_at(0.05, 1.0));
        assert_accepted(Command::Stop);
    }

    #[test]
    fn non_finite_linear_speed_is_rejected() {
        for speed in [f64::NAN, f64::INFINITY] {
            assert_rejected(RejectReason::LinearSpeedNotFinite, move_at(speed, 0.0));
        }
    }

    #[test]
    fn non_finite_angular_speed_is_rejected() {
        for speed in [f64::NAN, f64::INFINITY] {
            assert_rejected(RejectReason::AngularSpeedNotFinite, move_at(0.0, speed));
        }
    }

    // Tests aux bornes : `next_up` donne le plus petit f64 au-dessus de la limite.

    #[test]
    fn angular_speed_is_limited() {
        let max_rad_s = MAX_ANGULAR_SPEED_RAD_S;
        for direction in [1.0, -1.0] {
            assert_accepted(move_at(0.0, direction * max_rad_s));
            assert_rejected(
                RejectReason::AngularSpeedTooHigh { max_rad_s },
                move_at(0.0, direction * max_rad_s.next_up()),
            );
        }
    }

    #[test]
    fn linear_speed_is_limited() {
        let max_m_s = MAX_SPEED_M_S;
        for direction in [1.0, -1.0] {
            assert_accepted(move_at(direction * max_m_s, 0.0));
            assert_rejected(
                RejectReason::LinearSpeedTooHigh { max_m_s },
                move_at(direction * max_m_s.next_up(), 0.0),
            );
        }
    }

    #[test]
    fn turning_lowers_linear_speed_limit() {
        for angular_speed_rad_s in [1.0, -1.0] {
            let max_m_s = max_linear_speed_m_s(angular_speed_rad_s);
            // 0.1256 - 1.0 · 0.0566 / 2 = 0.0973 m/s
            assert_close(0.0973, max_m_s);

            let reason = RejectReason::LinearSpeedTooHigh { max_m_s };
            assert_accepted(move_at(max_m_s, angular_speed_rad_s));
            assert_rejected(reason, move_at(max_m_s.next_up(), angular_speed_rad_s));
        }
    }

    #[test]
    fn too_short_duration_is_rejected() {
        let min_ms = MIN_DURATION_MS;
        assert_accepted(move_during(min_ms));
        for duration_ms in [min_ms - 1, 0] {
            assert_rejected(
                RejectReason::DurationTooShort { min_ms },
                move_during(duration_ms),
            );
        }
    }

    #[test]
    fn too_long_duration_is_rejected() {
        let max_ms = MAX_DURATION_MS;
        assert_accepted(move_during(max_ms));
        assert_rejected(
            RejectReason::DurationTooLong { max_ms },
            move_during(max_ms + 1),
        );
    }
}
