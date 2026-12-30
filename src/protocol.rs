//! Messages échangés avec l'agent : un objet JSON par ligne. Aucune entrée-sortie ici.

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::SafetyVerdict;
use crate::command::{Command, CommandOutcome, RejectReason};
use crate::executor::Activity;

/// Message envoyé par l'agent.
/// `id` est choisi par l'expéditeur, qui peut ainsi relier la réponse à sa demande. L'agent envoie
/// un UUID, mais le robot se contente de le recopier : il ne vérifie ni sa forme, ni qu'il est
/// unique.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IncomingMessage {
    pub id: String,
    pub command: Instruction,
}

/// Ce que l'agent peut demander : agir, ou observer.
/// `GetState` n'est pas une `Command` : elle ne bouge rien, ne dure pas et n'a pas de fin. Avec
/// deux types, le compilateur garantit qu'elle n'entre jamais dans l'exécuteur.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(from = "InstructionJson")]
pub enum Instruction {
    Execute(Command),
    GetState,
}

/// Forme JSON d'une `Instruction` : pour l'agent, toutes s'écrivent de la même façon.
#[derive(Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
enum InstructionJson {
    Move {
        linear_speed_m_s: f64,
        angular_speed_rad_s: f64,
        duration_ms: u64,
    },
    Stop,
    GetState,
}

impl From<InstructionJson> for Instruction {
    fn from(json: InstructionJson) -> Self {
        match json {
            InstructionJson::Move {
                linear_speed_m_s,
                angular_speed_rad_s,
                duration_ms,
            } => Self::Execute(Command::Move {
                linear_speed_m_s,
                angular_speed_rad_s,
                duration_ms,
            }),
            InstructionJson::Stop => Self::Execute(Command::Stop),
            InstructionJson::GetState => Self::GetState,
        }
    }
}

/// Réponse du robot : la fin d'une commande, ou son état. Le nom du champ, `outcome` ou `state`,
/// dit à l'agent laquelle il lit.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(untagged)]
pub enum OutgoingMessage {
    /// `id` vaut None, donc `null` en JSON, si celui du message reçu est illisible.
    Outcome {
        id: Option<String>,
        outcome: CommandOutcome,
    },
    State {
        id: String,
        state: RobotState,
    },
}

/// Photo du robot au moment où la question est traitée.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct RobotState {
    #[serde(flatten)]
    pub activity: Activity,
    /// Verdict du garde-fou, et non les lectures brutes : sans le seuil, l'agent ne pourrait pas
    /// les interpréter. `clear` ne vaut que pour les quelques centimètres devant le robot.
    pub front_sensors: SafetyVerdict,
}

/// Lit une ligne reçue. En cas d'échec, l'erreur est directement la réponse à envoyer.
pub fn parse_message(line: &str) -> Result<IncomingMessage, OutgoingMessage> {
    serde_json::from_str(line).map_err(|error| OutgoingMessage::Outcome {
        id: recover_id(line),
        outcome: CommandOutcome::Rejected(RejectReason::InvalidMessage {
            detail: error.to_string(),
        }),
    })
}

/// Identifiant d'un message refusé, si la ligne est au moins du JSON correct.
fn recover_id(line: &str) -> Option<String> {
    let message: Value = serde_json::from_str(line).ok()?;
    message.get("id")?.as_str().map(str::to_owned)
}

/// Écrit une réponse sur une ligne, sans le saut de ligne final.
pub fn message_to_line(message: &OutgoingMessage) -> serde_json::Result<String> {
    serde_json::to_string(message)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::command::{InterruptReason, validate_command};
    use serde_json::json;

    const MOVE_LINE: &str = r#"{"id":"7","command":{"type":"move","linear_speed_m_s":0.1,"angular_speed_rad_s":-0.5,"duration_ms":2000}}"#;

    /// Ligne `move` d'identifiant 7 dont la vitesse linéaire est le texte JSON `speed`.
    fn line_with_linear_speed(speed: &str) -> String {
        MOVE_LINE.replace("0.1", speed)
    }

    /// Identifiant et détail du refus d'une ligne illisible.
    #[track_caller]
    fn refusal(line: &str) -> (Option<String>, String) {
        match parse_message(line) {
            Err(OutgoingMessage::Outcome {
                id,
                outcome: CommandOutcome::Rejected(RejectReason::InvalidMessage { detail }),
            }) => (id, detail),
            other => panic!("{line} devrait être illisible, obtenu {other:?}"),
        }
    }

    #[track_caller]
    fn outcome_line(outcome: CommandOutcome) -> String {
        let message = OutgoingMessage::Outcome {
            id: Some("7".to_owned()),
            outcome,
        };
        message_to_line(&message).expect("une réponse doit toujours pouvoir être écrite")
    }

    #[test]
    fn valid_lines_are_parsed() {
        let move_command = Command::Move {
            linear_speed_m_s: 0.1,
            angular_speed_rad_s: -0.5,
            duration_ms: 2000,
        };
        for (line, command) in [
            (MOVE_LINE, Instruction::Execute(move_command)),
            (
                r#"{"id":"7","command":{"type":"stop"}}"#,
                Instruction::Execute(Command::Stop),
            ),
            (
                r#"{"id":"7","command":{"type":"get_state"}}"#,
                Instruction::GetState,
            ),
        ] {
            let id = "7".to_owned();
            assert_eq!(Ok(IncomingMessage { id, command }), parse_message(line));
        }
    }

    #[test]
    fn every_outcome_has_a_flat_readable_line() {
        let rejected = CommandOutcome::Rejected;
        for (outcome, json) in [
            (
                CommandOutcome::Completed { executed_ms: 2016 },
                r#"{"status":"completed","executed_ms":2016}"#,
            ),
            (
                CommandOutcome::Interrupted {
                    reason: InterruptReason::ObstacleAhead,
                    executed_ms: 3584,
                },
                r#"{"status":"interrupted","reason":"obstacle_ahead","executed_ms":3584}"#,
            ),
            (
                CommandOutcome::Interrupted {
                    reason: InterruptReason::InvalidReading,
                    executed_ms: 0,
                },
                r#"{"status":"interrupted","reason":"invalid_reading","executed_ms":0}"#,
            ),
            (
                CommandOutcome::Interrupted {
                    reason: InterruptReason::StopRequested,
                    executed_ms: 32,
                },
                r#"{"status":"interrupted","reason":"stop_requested","executed_ms":32}"#,
            ),
            (
                rejected(RejectReason::LinearSpeedNotFinite),
                r#"{"status":"rejected","reason":"linear_speed_not_finite"}"#,
            ),
            (
                rejected(RejectReason::AngularSpeedNotFinite),
                r#"{"status":"rejected","reason":"angular_speed_not_finite"}"#,
            ),
            (
                rejected(RejectReason::LinearSpeedTooHigh { max_m_s: 0.5 }),
                r#"{"status":"rejected","reason":"linear_speed_too_high","max_m_s":0.5}"#,
            ),
            (
                rejected(RejectReason::AngularSpeedTooHigh { max_rad_s: 1.5 }),
                r#"{"status":"rejected","reason":"angular_speed_too_high","max_rad_s":1.5}"#,
            ),
            (
                rejected(RejectReason::DurationTooShort { min_ms: 32 }),
                r#"{"status":"rejected","reason":"duration_too_short","min_ms":32}"#,
            ),
            (
                rejected(RejectReason::DurationTooLong { max_ms: 4000 }),
                r#"{"status":"rejected","reason":"duration_too_long","max_ms":4000}"#,
            ),
            (
                rejected(RejectReason::AlreadyMoving { remaining_ms: 64 }),
                r#"{"status":"rejected","reason":"already_moving","remaining_ms":64}"#,
            ),
            (
                rejected(RejectReason::InvalidMessage {
                    detail: "a\nb".to_owned(),
                }),
                // Le saut de ligne est échappé : un message tient toujours sur une seule ligne.
                r#"{"status":"rejected","reason":"invalid_message","detail":"a\nb"}"#,
            ),
        ] {
            assert_eq!(
                format!(r#"{{"id":"7","outcome":{json}}}"#),
                outcome_line(outcome)
            );
        }
    }

    #[test]
    fn state_has_a_flat_readable_line() {
        let moving = Activity::Moving { remaining_ms: 960 };
        for (activity, front_sensors, json) in [
            (
                Activity::Idle,
                SafetyVerdict::Clear,
                r#"{"activity":"idle","front_sensors":"clear"}"#,
            ),
            (
                moving,
                SafetyVerdict::ObstacleAhead,
                r#"{"activity":"moving","remaining_ms":960,"front_sensors":"obstacle_ahead"}"#,
            ),
            (
                Activity::Idle,
                SafetyVerdict::InvalidReading,
                r#"{"activity":"idle","front_sensors":"invalid_reading"}"#,
            ),
        ] {
            let state = RobotState {
                activity,
                front_sensors,
            };
            let id = "7".to_owned();
            let line = message_to_line(&OutgoingMessage::State { id, state })
                .expect("un état doit toujours pouvoir être écrit");
            assert_eq!(format!(r#"{{"id":"7","state":{json}}}"#), line);
        }
    }

    #[test]
    fn unreadable_line_is_answered_with_its_cause() {
        for (line, id, cause) in [
            // JSON mal formé : l'identifiant est perdu avec le reste.
            ("", None, "EOF"),
            ("avance", None, "expected value"),
            (r#"{"id":"7","command":{"type":"stop"}"#, None, "EOF"),
            // JSON correct mais message incomplet ou faux : l'identifiant est récupéré.
            ("[]", None, "invalid length"),
            (r#"{"command":{"type":"stop"}}"#, None, "missing field `id`"),
            // Une seule forme d'identifiant : le texte.
            (
                r#"{"id":7,"command":{"type":"stop"}}"#,
                None,
                "invalid type: integer `7`, expected a string",
            ),
            (r#"{"id":"7"}"#, Some("7"), "missing field `command`"),
            (
                r#"{"id":"7","command":{}}"#,
                Some("7"),
                "missing field `type`",
            ),
            (
                r#"{"id":"7","command":{"type":"move","linear_speed_m_s":0.1,"angular_speed_rad_s":0}}"#,
                Some("7"),
                "missing field `duration_ms`",
            ),
            (
                r#"{"id":"7","command":{"type":"jump"}}"#,
                Some("7"),
                "unknown variant `jump`, expected one of `move`, `stop`, `get_state`",
            ),
            (
                r#"{"id":"7","command":{"type":"move","linear_speed_m_s":0.1,"angular_speed_rad_s":0,"duration_ms":-5}}"#,
                Some("7"),
                "invalid value: integer `-5`",
            ),
            // Ignorer un champ inconnu ferait croire à l'agent qu'il a été pris en compte.
            (
                r#"{"id":"7","command":{"type":"move","linear_speed_m_s":0.1,"angular_speed_rad_s":0,"duration_ms":500,"distance_m":1}}"#,
                Some("7"),
                "unknown field `distance_m`",
            ),
            (
                r#"{"id":"7","command":{"type":"stop"},"urgent":true}"#,
                Some("7"),
                "unknown field `urgent`",
            ),
        ] {
            let (actual_id, detail) = refusal(line);
            assert_eq!(id, actual_id.as_deref(), "{line}");
            assert!(detail.contains(cause), "{line} : {detail}");
        }
    }

    #[test]
    fn truncated_line_never_panics() {
        for length in 0..MOVE_LINE.len() {
            refusal(&MOVE_LINE[..length]);
        }
    }

    #[test]
    fn non_finite_speed_cannot_be_received() {
        // JSON n'a pas de NaN ni d'infini. Python écrit quand même `NaN` et `Infinity`, ce qui
        // rend toute la ligne illisible, identifiant compris.
        for speed in ["NaN", "Infinity", "-Infinity", "1e999"] {
            let (id, _) = refusal(&line_with_linear_speed(speed));
            assert_eq!(None, id, "{speed}");
        }
        // Les remplaçants habituels sont du JSON correct, mais pas des nombres.
        for speed in ["null", r#""NaN""#] {
            let (id, detail) = refusal(&line_with_linear_speed(speed));
            assert_eq!(Some("7"), id.as_deref(), "{speed}");
            assert!(detail.contains("expected f64"), "{speed} : {detail}");
        }
    }

    #[test]
    fn non_finite_speed_is_sent_as_null() {
        // serde_json n'échoue pas : la valeur est perdue en silence.
        for max_m_s in [f64::NAN, f64::INFINITY] {
            let line = outcome_line(CommandOutcome::Rejected(RejectReason::LinearSpeedTooHigh {
                max_m_s,
            }));
            assert!(line.contains(r#""max_m_s":null"#), "{line}");
        }
    }

    #[test]
    fn announced_limit_is_accepted_when_sent_back() {
        // L'écriture puis la lecture du nombre ne doivent pas le faire dépasser la limite.
        for angular_speed_rad_s in (0..180).map(|hundredths| f64::from(hundredths) / 100.0) {
            let command = |linear_speed_m_s| Command::Move {
                linear_speed_m_s,
                angular_speed_rad_s,
                duration_ms: 1000,
            };
            let Err(RejectReason::LinearSpeedTooHigh { max_m_s }) = validate_command(command(1.0))
            else {
                panic!("1 m/s devrait être trop rapide à {angular_speed_rad_s} rad/s");
            };
            let line = json!({"id": "7", "command": {
                "type": "move",
                "linear_speed_m_s": max_m_s,
                "angular_speed_rad_s": angular_speed_rad_s,
                "duration_ms": 1000,
            }})
            .to_string();
            let sent_back = command(max_m_s);
            assert_eq!(
                Ok(IncomingMessage {
                    id: "7".to_owned(),
                    command: Instruction::Execute(sent_back),
                }),
                parse_message(&line)
            );
            assert_eq!(Ok(sent_back), validate_command(sent_back));
        }
    }
}
