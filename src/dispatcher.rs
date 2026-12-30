//! Relie chaque résultat de l'exécuteur à la demande qu'il concerne. Aucune entrée-sortie ici.

use crate::command::{CommandOutcome, InterruptReason};
use crate::executor::{Execution, next_step, receive_command};
use crate::protocol::{IncomingMessage, OutgoingMessage};

/// Réponse et client à qui l'envoyer.
pub type Reply<C> = (C, OutgoingMessage);

/// Origine d'une commande acceptée. Le client est retenu avec l'identifiant : deux clients
/// successifs peuvent choisir le même.
struct Requester<C> {
    client: C,
    id: u64,
}

impl<C> Requester<C> {
    fn reply(self, outcome: CommandOutcome) -> Reply<C> {
        let message = OutgoingMessage {
            id: Some(self.id),
            outcome,
        };
        (self.client, message)
    }
}

/// Exécuteur, plus l'origine de la commande en cours : l'exécuteur ne connaît pas les
/// identifiants. `C` désigne un client : une connexion en vrai, un simple nom dans les tests.
pub struct Dispatcher<C> {
    execution: Execution,
    /// None quand `execution` est au repos.
    current: Option<Requester<C>>,
}

impl<C> Dispatcher<C> {
    pub fn new() -> Self {
        Self {
            execution: Execution::Idle,
            current: None,
        }
    }

    /// Traite un message reçu, et renvoie la réponse à envoyer tout de suite s'il y en a une.
    pub fn receive(
        &mut self,
        client: C,
        message: Result<IncomingMessage, OutgoingMessage>,
    ) -> Option<Reply<C>> {
        let message = match message {
            Ok(message) => message,
            Err(refusal) => return Some((client, refusal)),
        };
        let requester = Requester {
            client,
            id: message.id,
        };
        let (execution, outcome) = receive_command(self.execution, message.command);
        self.execution = execution;
        match outcome {
            // Le refus concerne la nouvelle commande, celle en cours continue.
            Some(CommandOutcome::Rejected(_)) => outcome.map(|rejected| requester.reply(rejected)),
            // Tout autre résultat concerne la commande que la nouvelle remplace.
            _ => {
                let replaced = self.current.replace(requester);
                replaced
                    .zip(outcome)
                    .map(|(replaced, outcome)| replaced.reply(outcome))
            }
        }
    }

    /// Un pas d'exécution : vitesses (linéaire en m/s, angulaire en rad/s) à appliquer, et
    /// réponse à envoyer si la commande en cours vient de finir. Voir `executor::next_step`.
    pub fn next_step(
        &mut self,
        guard_correction: Option<InterruptReason>,
    ) -> ((f64, f64), Option<Reply<C>>) {
        let (execution, speeds, outcome) = next_step(self.execution, guard_correction);
        self.execution = execution;
        let reply = outcome.and_then(|outcome| Some(self.current.take()?.reply(outcome)));
        (speeds, reply)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::TIME_STEP_MS;
    use crate::command::{Command, RejectReason};
    use crate::protocol::parse_message;

    const AGENT: &str = "agent";
    const STEPS: u64 = 3;
    const MOVE: Command = Command::Move {
        linear_speed_m_s: 0.05,
        angular_speed_rad_s: 0.5,
        duration_ms: STEPS * TIME_STEP_MS,
    };

    fn message(id: u64, command: Command) -> Result<IncomingMessage, OutgoingMessage> {
        Ok(IncomingMessage { id, command })
    }

    fn reply(client: &str, id: u64, outcome: CommandOutcome) -> Option<Reply<&str>> {
        let id = Some(id);
        Some((client, OutgoingMessage { id, outcome }))
    }

    fn completed(steps: u64) -> CommandOutcome {
        CommandOutcome::Completed {
            executed_ms: steps * TIME_STEP_MS,
        }
    }

    /// Répartiteur qui exécute `MOVE`, demandé par `AGENT` avec l'identifiant 1.
    fn moving(steps_done: u64) -> Dispatcher<&'static str> {
        let mut dispatcher = Dispatcher::new();
        assert_eq!(None, dispatcher.receive(AGENT, message(1, MOVE)));
        for _ in 0..steps_done {
            assert_eq!(None, dispatcher.next_step(None).1);
        }
        dispatcher
    }

    #[test]
    fn completed_move_is_answered_once_with_its_id() {
        let mut dispatcher = moving(STEPS);
        assert_eq!(
            reply(AGENT, 1, completed(STEPS)),
            dispatcher.next_step(None).1
        );
        assert_eq!(None, dispatcher.next_step(None).1);
    }

    #[test]
    fn move_interrupted_by_guard_is_answered_with_its_id() {
        let interrupted = CommandOutcome::Interrupted {
            reason: InterruptReason::ObstacleAhead,
            executed_ms: TIME_STEP_MS,
        };
        assert_eq!(
            reply(AGENT, 1, interrupted),
            moving(2).next_step(Some(InterruptReason::ObstacleAhead)).1
        );
    }

    #[test]
    fn second_move_is_rejected_and_first_keeps_its_id() {
        let mut dispatcher = moving(1);
        let busy = RejectReason::AlreadyMoving {
            remaining_ms: (STEPS - 1) * TIME_STEP_MS,
        };
        assert_eq!(
            reply(AGENT, 2, CommandOutcome::Rejected(busy)),
            dispatcher.receive(AGENT, message(2, MOVE))
        );
        for _ in 1..STEPS {
            assert_eq!(None, dispatcher.next_step(None).1);
        }
        assert_eq!(
            reply(AGENT, 1, completed(STEPS)),
            dispatcher.next_step(None).1
        );
    }

    #[test]
    fn stop_and_interrupted_move_are_each_answered_with_their_id() {
        let mut dispatcher = moving(2);
        let interrupted = CommandOutcome::Interrupted {
            reason: InterruptReason::StopRequested,
            executed_ms: 2 * TIME_STEP_MS,
        };
        assert_eq!(
            reply(AGENT, 1, interrupted),
            dispatcher.receive(AGENT, message(2, Command::Stop))
        );
        assert_eq!(reply(AGENT, 2, completed(0)), dispatcher.next_step(None).1);
    }

    #[test]
    fn unreadable_message_is_answered_without_disturbing_move() {
        let mut dispatcher = moving(STEPS);
        let refusal = parse_message("avance").expect_err("ce n'est pas du JSON");
        assert_eq!(
            Some((AGENT, refusal.clone())),
            dispatcher.receive(AGENT, Err(refusal))
        );
        assert_eq!(
            reply(AGENT, 1, completed(STEPS)),
            dispatcher.next_step(None).1
        );
    }

    #[test]
    fn outcome_goes_to_client_who_asked_even_with_same_id() {
        // L'agent est parti, un autre client arrive et choisit lui aussi l'identifiant 1.
        let mut dispatcher = moving(STEPS);
        let busy = RejectReason::AlreadyMoving { remaining_ms: 0 };
        assert_eq!(
            reply("autre", 1, CommandOutcome::Rejected(busy)),
            dispatcher.receive("autre", message(1, MOVE))
        );
        assert_eq!(
            reply(AGENT, 1, completed(STEPS)),
            dispatcher.next_step(None).1
        );
    }
}
