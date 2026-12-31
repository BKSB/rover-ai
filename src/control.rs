//! Un tour de la boucle de commande, du message reçu aux vitesses des roues. Aucun appel Webots.

use crate::command::InterruptReason;
use crate::dispatcher::{Dispatcher, Reply};
use crate::protocol::{IncomingMessage, OutgoingMessage};
use crate::{
    MAX_WHEEL_ANGULAR_SPEED_RAD_S, SafetyVerdict, guard_wheel_speeds, interrupt_reason,
    limit_wheel_speeds, wheel_angular_speeds,
};

/// Client et message qu'il a envoyé.
pub type Received<C> = (C, Result<IncomingMessage, OutgoingMessage>);

/// Ce qu'il faut faire à ce pas de simulation.
pub struct ControlStep<C> {
    /// Vitesses (gauche, droite) des roues en rad/s, ou None si elles ne sont pas calculables.
    pub wheel_speeds_rad_s: Option<(f64, f64)>,
    /// Cause de la correction du garde-fou, à redonner au pas suivant : l'exécuteur l'apprend
    /// alors et interrompt la commande.
    pub guard_correction: Option<InterruptReason>,
    /// Réponses à envoyer, dans l'ordre.
    pub replies: [Option<Reply<C>>; 2],
}

/// Un pas de commande. `guard_correction` est celle rendue par le pas précédent, et `verdict`
/// celui des capteurs avant à ce pas.
pub fn control_step<C>(
    dispatcher: &mut Dispatcher<C>,
    guard_correction: Option<InterruptReason>,
    received: Option<Received<C>>,
    verdict: SafetyVerdict,
) -> ControlStep<C> {
    let reply_on_receipt =
        received.and_then(|(client, message)| dispatcher.receive(client, message, verdict));
    let ((linear_speed_m_s, angular_speed_rad_s), reply) = dispatcher.next_step(guard_correction);

    // La limite absorbe l'arrondi : à pleine vitesse, le calcul donne 6.280000000000001 rad/s,
    // juste au-dessus du maxVelocity des moteurs (6.28).
    let requested_rad_s = wheel_angular_speeds(linear_speed_m_s, angular_speed_rad_s)
        .map(|(left, right)| limit_wheel_speeds(left, right, MAX_WHEEL_ANGULAR_SPEED_RAD_S));
    let wheel_speeds_rad_s =
        requested_rad_s.map(|(left, right)| guard_wheel_speeds(left, right, verdict));

    let guard_is_active = wheel_speeds_rad_s != requested_rad_s;
    ControlStep {
        wheel_speeds_rad_s,
        guard_correction: guard_is_active.then(|| interrupt_reason(verdict)).flatten(),
        replies: [reply_on_receipt, reply],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::TIME_STEP_MS;
    use crate::protocol::{message_to_line, parse_message};
    use serde::Deserialize;
    use serde_json::{Value, json};

    /// Échanges enregistrés sur le contrôleur dans Webots. Le faux robot de l'agent rejoue le même
    /// fichier (`agent/tests/test_fake_robot.py`) : si une règle change ici, ce test échoue, et une
    /// fois le fichier corrigé, c'est celui du faux robot qui échoue.
    const CONTRACT: &str = include_str!("../contract/replies.jsonl");
    /// Bien plus que la commande la plus longue : une réponse qui ne vient pas est un échec, pas
    /// une attente sans fin.
    const MAX_STEPS: u64 = 1000;

    #[derive(Deserialize)]
    #[serde(deny_unknown_fields)]
    struct Exchange {
        command: Value,
        /// Durée de marche avant au bout de laquelle les capteurs voient le mur : 0 s'il est déjà
        /// là, None s'il n'y en a pas.
        obstacle_after_ms: Option<u64>,
        reply: Value,
    }

    /// Réponse à `command`, sans son identifiant, d'un robot au repos.
    fn reply_to(command: &Value, obstacle_after_ms: Option<u64>) -> Value {
        let line = json!({"id": "1", "command": command}).to_string();
        let mut received = Some(((), parse_message(&line)));
        let mut dispatcher = Dispatcher::new();
        let mut guard_correction = None;
        let mut forward_ms = 0;
        for _ in 0..MAX_STEPS {
            let verdict = match obstacle_after_ms {
                Some(after_ms) if forward_ms >= after_ms => SafetyVerdict::ObstacleAhead,
                _ => SafetyVerdict::Clear,
            };
            let step = control_step(&mut dispatcher, guard_correction, received.take(), verdict);
            if let Some(((), message)) = step.replies.into_iter().flatten().next() {
                return content(&message);
            }
            guard_correction = step.guard_correction;
            let (left, right) = step
                .wheel_speeds_rad_s
                .expect("la géométrie du robot est valide");
            if left + right > 0.0 {
                forward_ms += TIME_STEP_MS;
            }
        }
        panic!("aucune réponse à {line} en {MAX_STEPS} pas");
    }

    /// Ce que l'agent garde d'une réponse : le contenu de `outcome` ou de `state`.
    fn content(message: &OutgoingMessage) -> Value {
        let line = message_to_line(message).expect("une réponse doit toujours pouvoir être écrite");
        let reply: Value = serde_json::from_str(&line).expect("une réponse est du JSON");
        ["outcome", "state"]
            .iter()
            .find_map(|name| reply.get(name))
            .expect("une réponse contient un résultat ou un état")
            .clone()
    }

    #[test]
    fn controller_answers_as_recorded_in_contract() {
        for (index, line) in CONTRACT.lines().enumerate() {
            let number = index + 1;
            let Exchange {
                command,
                obstacle_after_ms,
                reply,
            } = serde_json::from_str(line)
                .unwrap_or_else(|error| panic!("contract/replies.jsonl:{number} : {error}"));
            assert_eq!(
                reply,
                reply_to(&command, obstacle_after_ms),
                "contract/replies.jsonl:{number} : {command}"
            );
        }
    }
}
