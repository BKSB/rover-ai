//! Relie chaque résultat de l'exécuteur à la demande qu'il concerne. Aucune entrée-sortie ici.

use crate::SafetyVerdict;
use crate::command::{CommandOutcome, InterruptReason};
use crate::executor::{Execution, activity, next_step, receive_command};
use crate::protocol::{IncomingMessage, Instruction, OutgoingMessage, RobotState};

/// Réponse et client à qui l'envoyer.
pub type Reply<C> = (C, OutgoingMessage);

/// Origine d'une commande acceptée. Le client est retenu avec l'identifiant : deux clients
/// successifs peuvent choisir le même.
struct Requester<C> {
    client: C,
    id: String,
}

impl<C> Requester<C> {
    fn reply(self, outcome: CommandOutcome) -> Reply<C> {
        let message = OutgoingMessage::Outcome {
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
    /// `verdict` : celui des capteurs avant à ce pas, pour `GetState`.
    pub fn receive(
        &mut self,
        client: C,
        message: Result<IncomingMessage, OutgoingMessage>,
        verdict: SafetyVerdict,
    ) -> Option<Reply<C>> {
        let IncomingMessage { id, command } = match message {
            Ok(message) => message,
            Err(refusal) => return Some((client, refusal)),
        };
        let command = match command {
            Instruction::Execute(command) => command,
            // Répondu tout de suite, même pendant un déplacement : regarder ne change rien.
            // Une fin annoncée à ce même pas n'y figure pas encore, sa réponse part juste après.
            Instruction::GetState => {
                let state = RobotState {
                    activity: activity(self.execution),
                    front_sensors: verdict,
                };
                return Some((client, OutgoingMessage::State { id, state }));
            }
        };
        let requester = Requester { client, id };
        let (execution, outcome) = receive_command(self.execution, command);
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
    use crate::executor::Activity;
    use crate::protocol::parse_message;

    const AGENT: &str = "agent";
    const VERDICT: SafetyVerdict = SafetyVerdict::Clear;
    const STEPS: u64 = 3;
    const MOVE: Command = Command::Move {
        linear_speed_m_s: 0.05,
        angular_speed_rad_s: 0.5,
        duration_ms: STEPS * TIME_STEP_MS,
    };

    fn message(id: &str, command: Command) -> Result<IncomingMessage, OutgoingMessage> {
        let id = id.to_owned();
        let command = Instruction::Execute(command);
        Ok(IncomingMessage { id, command })
    }

    /// Réponse à une question `GetState` posée par `AGENT` avec l'identifiant 9.
    fn state_reply(dispatcher: &mut Dispatcher<&'static str>) -> Option<Reply<&'static str>> {
        let question = IncomingMessage {
            id: "9".to_owned(),
            command: Instruction::GetState,
        };
        dispatcher.receive(AGENT, Ok(question), VERDICT)
    }

    fn state(activity: Activity) -> Option<Reply<&'static str>> {
        let state = RobotState {
            activity,
            front_sensors: VERDICT,
        };
        let id = "9".to_owned();
        Some((AGENT, OutgoingMessage::State { id, state }))
    }

    fn reply<'a>(client: &'a str, id: &str, outcome: CommandOutcome) -> Option<Reply<&'a str>> {
        let id = Some(id.to_owned());
        Some((client, OutgoingMessage::Outcome { id, outcome }))
    }

    fn completed(steps: u64) -> CommandOutcome {
        CommandOutcome::Completed {
            executed_ms: steps * TIME_STEP_MS,
        }
    }

    /// Répartiteur qui exécute `MOVE`, demandé par `AGENT` avec l'identifiant 1.
    fn moving(steps_done: u64) -> Dispatcher<&'static str> {
        let mut dispatcher = Dispatcher::new();
        assert_eq!(None, dispatcher.receive(AGENT, message("1", MOVE), VERDICT));
        for _ in 0..steps_done {
            assert_eq!(None, dispatcher.next_step(None).1);
        }
        dispatcher
    }

    #[test]
    fn completed_move_is_answered_once_with_its_id() {
        let mut dispatcher = moving(STEPS);
        assert_eq!(
            reply(AGENT, "1", completed(STEPS)),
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
            reply(AGENT, "1", interrupted),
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
            reply(AGENT, "2", CommandOutcome::Rejected(busy)),
            dispatcher.receive(AGENT, message("2", MOVE), VERDICT)
        );
        for _ in 1..STEPS {
            assert_eq!(None, dispatcher.next_step(None).1);
        }
        assert_eq!(
            reply(AGENT, "1", completed(STEPS)),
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
            reply(AGENT, "1", interrupted),
            dispatcher.receive(AGENT, message("2", Command::Stop), VERDICT)
        );
        assert_eq!(
            reply(AGENT, "2", completed(0)),
            dispatcher.next_step(None).1
        );
    }

    #[test]
    fn unreadable_message_is_answered_without_disturbing_move() {
        let mut dispatcher = moving(STEPS);
        let refusal = parse_message("avance").expect_err("ce n'est pas du JSON");
        assert_eq!(
            Some((AGENT, refusal.clone())),
            dispatcher.receive(AGENT, Err(refusal), VERDICT)
        );
        assert_eq!(
            reply(AGENT, "1", completed(STEPS)),
            dispatcher.next_step(None).1
        );
    }

    #[test]
    fn state_has_guard_verdict() {
        for verdict in [
            SafetyVerdict::Clear,
            SafetyVerdict::ObstacleAhead,
            SafetyVerdict::InvalidReading,
        ] {
            let question = IncomingMessage {
                id: "9".to_owned(),
                command: Instruction::GetState,
            };
            let state = RobotState {
                activity: Activity::Idle,
                front_sensors: verdict,
            };
            let id = "9".to_owned();
            assert_eq!(
                Some((AGENT, OutgoingMessage::State { id, state })),
                Dispatcher::new().receive(AGENT, Ok(question), verdict)
            );
        }
    }

    #[test]
    fn state_is_answered_during_move_without_disturbing_it() {
        let mut dispatcher = moving(0);
        for steps_done in 0..STEPS {
            let remaining_ms = (STEPS - steps_done) * TIME_STEP_MS;
            assert_eq!(
                state(Activity::Moving { remaining_ms }),
                state_reply(&mut dispatcher)
            );
            let (speeds, reply) = dispatcher.next_step(None);
            assert_eq!((0.05, 0.5), speeds);
            assert_eq!(None, reply);
        }
        // La question posée au pas où le déplacement se termine n'efface pas sa réponse.
        assert_eq!(
            state(Activity::Moving { remaining_ms: 0 }),
            state_reply(&mut dispatcher)
        );
        assert_eq!(
            reply(AGENT, "1", completed(STEPS)),
            dispatcher.next_step(None).1
        );
        assert_eq!(state(Activity::Idle), state_reply(&mut dispatcher));
    }

    #[test]
    fn outcome_goes_to_client_who_asked_even_with_same_id() {
        // L'agent est parti, un autre client arrive et choisit lui aussi l'identifiant 1.
        let mut dispatcher = moving(STEPS);
        let busy = RejectReason::AlreadyMoving { remaining_ms: 0 };
        assert_eq!(
            reply("autre", "1", CommandOutcome::Rejected(busy)),
            dispatcher.receive("autre", message("1", MOVE), VERDICT)
        );
        assert_eq!(
            reply(AGENT, "1", completed(STEPS)),
            dispatcher.next_step(None).1
        );
    }
}
