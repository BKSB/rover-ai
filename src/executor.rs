//! Exécution d'une commande, pas de simulation par pas de simulation. Aucun appel Webots.

use serde::Serialize;

use crate::TIME_STEP_MS;
use crate::command::{Command, CommandOutcome, InterruptReason, RejectReason, validate_command};

/// Vitesses (linéaire en m/s, angulaire en rad/s) d'un robot immobile.
const AT_REST: (f64, f64) = (0.0, 0.0);

/// Ce que fait l'exécuteur entre deux pas de simulation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Execution {
    Idle,
    Running { command: Command, steps_left: u64 },
}

/// Ce que fait le robot, tel que l'agent le voit.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(tag = "activity", rename_all = "snake_case")]
pub enum Activity {
    Idle,
    /// `remaining_ms` a le même sens que dans `RejectReason::AlreadyMoving`. Il vaut 0 au pas où
    /// la fin du déplacement va être annoncée.
    Moving {
        remaining_ms: u64,
    },
}

/// Nombre de pas d'une commande. L'arrondi au plus proche limite l'écart à un demi-pas, et la
/// durée réelle est annoncée dans `CommandOutcome`. `Stop` n'a rien à exécuter : 0 pas.
fn step_count(command: Command) -> u64 {
    match command {
        Command::Stop => 0,
        Command::Move { duration_ms, .. } => (duration_ms + TIME_STEP_MS / 2) / TIME_STEP_MS,
    }
}

fn elapsed_ms(steps: u64) -> u64 {
    steps * TIME_STEP_MS
}

/// Ce que fait le robot à cet instant. Ne modifie rien.
pub fn activity(execution: Execution) -> Activity {
    match execution {
        Execution::Idle => Activity::Idle,
        Execution::Running { steps_left, .. } => Activity::Moving {
            remaining_ms: elapsed_ms(steps_left),
        },
    }
}

/// Reçoit une commande : la valide, puis la démarre si le robot est libre.
/// Pendant un déplacement, `Stop` l'interrompt, mais un autre `Move` est refusé : l'agent l'a
/// décidé sans connaître la fin du premier. Pour changer d'avis, il envoie `Stop` d'abord.
pub fn receive_command(
    execution: Execution,
    command: Command,
) -> (Execution, Option<CommandOutcome>) {
    let command = match validate_command(command) {
        Ok(command) => command,
        Err(reason) => return (execution, Some(CommandOutcome::Rejected(reason))),
    };
    let started = Execution::Running {
        command,
        steps_left: step_count(command),
    };
    match (execution, command) {
        (Execution::Idle, _) => (started, None),
        (
            Execution::Running {
                command: current,
                steps_left,
            },
            Command::Stop,
        ) => {
            let interrupted = CommandOutcome::Interrupted {
                reason: InterruptReason::StopRequested,
                executed_ms: elapsed_ms(step_count(current) - steps_left),
            };
            (started, Some(interrupted))
        }
        (Execution::Running { steps_left, .. }, Command::Move { .. }) => {
            let busy = RejectReason::AlreadyMoving {
                remaining_ms: elapsed_ms(steps_left),
            };
            (execution, Some(CommandOutcome::Rejected(busy)))
        }
    }
}

/// Un pas d'exécution : nouvel état, vitesses (linéaire en m/s, angulaire en rad/s) à appliquer
/// pendant ce pas, et résultat de la commande si elle vient de finir.
/// `guard_correction` est la cause de la correction du garde-fou au pas précédent, s'il y en a
/// eu une. La fin est annoncée au pas qui suit le dernier : avant, on ne sait pas si le
/// garde-fou l'a corrigé.
pub fn next_step(
    execution: Execution,
    guard_correction: Option<InterruptReason>,
) -> (Execution, (f64, f64), Option<CommandOutcome>) {
    let Execution::Running {
        command,
        steps_left,
    } = execution
    else {
        return (Execution::Idle, AT_REST, None);
    };
    let steps_done = step_count(command) - steps_left;

    // Sans pas déjà fait, la correction concerne la commande d'avant.
    if let Some(reason) = guard_correction
        && steps_done > 0
    {
        // Le pas corrigé n'a pas été exécuté comme demandé : il ne compte pas.
        let interrupted = CommandOutcome::Interrupted {
            reason,
            executed_ms: elapsed_ms(steps_done - 1),
        };
        return (Execution::Idle, AT_REST, Some(interrupted));
    }

    match command {
        Command::Move {
            linear_speed_m_s,
            angular_speed_rad_s,
            ..
        } if steps_left > 0 => {
            let execution = Execution::Running {
                command,
                steps_left: steps_left - 1,
            };
            (execution, (linear_speed_m_s, angular_speed_rad_s), None)
        }
        Command::Move { .. } | Command::Stop => {
            let completed = CommandOutcome::Completed {
                executed_ms: elapsed_ms(steps_done),
            };
            (Execution::Idle, AT_REST, Some(completed))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LINEAR_M_S: f64 = 0.05;
    const ANGULAR_RAD_S: f64 = 0.5;
    const STEPS: u64 = 5;
    const OBSTACLE: Option<InterruptReason> = Some(InterruptReason::ObstacleAhead);

    fn move_during(duration_ms: u64) -> Command {
        Command::Move {
            linear_speed_m_s: LINEAR_M_S,
            angular_speed_rad_s: ANGULAR_RAD_S,
            duration_ms,
        }
    }

    /// Déplacement de `STEPS` pas, dont `steps_done` déjà exécutés.
    fn moving(steps_done: u64) -> Execution {
        Execution::Running {
            command: move_during(STEPS * TIME_STEP_MS),
            steps_left: STEPS - steps_done,
        }
    }

    #[test]
    fn idle_stays_at_rest() {
        assert_eq!(
            (Execution::Idle, AT_REST, None),
            next_step(Execution::Idle, None)
        );
    }

    #[test]
    fn move_lasts_exactly_its_steps_then_stops() {
        let command = move_during(STEPS * TIME_STEP_MS);
        let (mut execution, outcome) = receive_command(Execution::Idle, command);
        assert_eq!(None, outcome);

        for step in 1..=STEPS {
            let (next, speeds, outcome) = next_step(execution, None);
            assert_eq!((LINEAR_M_S, ANGULAR_RAD_S), speeds, "au pas {step}");
            assert_eq!(None, outcome, "au pas {step}");
            execution = next;
        }

        let completed = CommandOutcome::Completed {
            executed_ms: STEPS * TIME_STEP_MS,
        };
        assert_eq!(
            (Execution::Idle, AT_REST, Some(completed)),
            next_step(execution, None)
        );
    }

    #[test]
    fn guard_correction_interrupts_move() {
        // La correction porte sur le dernier pas fait, qui ne compte donc pas comme exécuté.
        // Le cas `STEPS` est celui d'une correction au tout dernier pas de la commande.
        for reason in [
            InterruptReason::ObstacleAhead,
            InterruptReason::InvalidReading,
        ] {
            for steps_done in [1, 3, STEPS] {
                let interrupted = CommandOutcome::Interrupted {
                    reason,
                    executed_ms: (steps_done - 1) * TIME_STEP_MS,
                };
                assert_eq!(
                    (Execution::Idle, AT_REST, Some(interrupted)),
                    next_step(moving(steps_done), Some(reason)),
                    "après {steps_done} pas"
                );
            }
        }
    }

    #[test]
    fn correction_of_previous_command_does_not_interrupt_new_one() {
        assert_eq!(
            (moving(1), (LINEAR_M_S, ANGULAR_RAD_S), None),
            next_step(moving(0), OBSTACLE)
        );
    }

    #[test]
    fn rejected_command_changes_nothing() {
        let command = move_during(0);
        let reason = validate_command(command).expect_err("une durée nulle doit être refusée");
        let rejected = CommandOutcome::Rejected(reason);
        for execution in [Execution::Idle, moving(3)] {
            assert_eq!(
                (execution, Some(rejected.clone())),
                receive_command(execution, command)
            );
        }
    }

    #[test]
    fn stop_interrupts_move_then_completes() {
        let (execution, outcome) = receive_command(moving(3), Command::Stop);
        let interrupted = CommandOutcome::Interrupted {
            reason: InterruptReason::StopRequested,
            executed_ms: 3 * TIME_STEP_MS,
        };
        assert_eq!(Some(interrupted), outcome);

        let completed = CommandOutcome::Completed { executed_ms: 0 };
        assert_eq!(
            (Execution::Idle, AT_REST, Some(completed)),
            next_step(execution, None)
        );
    }

    #[test]
    fn move_during_another_is_rejected_and_first_continues() {
        let busy = RejectReason::AlreadyMoving {
            remaining_ms: (STEPS - 3) * TIME_STEP_MS,
        };
        assert_eq!(
            (moving(3), Some(CommandOutcome::Rejected(busy))),
            receive_command(moving(3), move_during(1000))
        );
    }

    #[test]
    fn activity_gives_time_left() {
        assert_eq!(Activity::Idle, activity(Execution::Idle));
        for steps_done in [0, 3, STEPS] {
            let remaining_ms = (STEPS - steps_done) * TIME_STEP_MS;
            assert_eq!(
                Activity::Moving { remaining_ms },
                activity(moving(steps_done)),
                "après {steps_done} pas"
            );
        }
    }

    #[test]
    fn duration_is_rounded_to_nearest_step() {
        // Un pas dure 32 ms, donc 48 ms est à mi-chemin entre 1 et 2 pas.
        for (duration_ms, steps) in [(32, 1), (47, 1), (48, 2), (50, 2), (1000, 31), (4000, 125)] {
            assert_eq!(
                steps,
                step_count(move_during(duration_ms)),
                "{duration_ms} ms"
            );
        }
    }
}
