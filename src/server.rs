//! Serveur TCP qui reçoit les messages de l'agent. Il lit sur ses propres fils et dépose tout
//! dans une file : la boucle Webots n'attend jamais qu'un message arrive.

use std::io::{self, BufRead, BufReader, Write};
use std::net::{Ipv4Addr, Shutdown, TcpListener, TcpStream};
use std::sync::Arc;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::protocol::{IncomingMessage, OutgoingMessage, message_to_line, parse_message};

/// Cette machine uniquement : sur toutes les interfaces, n'importe qui sur le réseau local
/// pourrait commander les moteurs.
const HOST: Ipv4Addr = Ipv4Addr::LOCALHOST;
const PORT: u16 = 4242;

/// C'est la boucle Webots qui écrit les réponses. Sans ce délai, un client qui ne lit plus les
/// siennes finirait par la bloquer (mesuré : après environ 2000 réponses).
const WRITE_TIMEOUT: Duration = Duration::from_millis(1);

/// Temps laissé au fil lecteur pour constater le départ d'un client. Sans lui, un client qui se
/// reconnecte aussitôt est parfois refusé à cause de sa propre connexion précédente (mesuré :
/// 2 fois sur 3000).
const DEPARTURE_DELAY: Duration = Duration::from_millis(50);

/// Connexion d'un client, pour lui répondre. Elle reste ouverte tant qu'une réponse est due.
#[derive(Clone, Debug)]
pub struct Client(Arc<TcpStream>);

impl Client {
    /// Envoie une réponse. Après un échec, la ligne est peut-être coupée en deux : la connexion
    /// est inutilisable, donc fermée, ce qui laisse la place à un autre client.
    pub fn send(&self, message: &OutgoingMessage) -> io::Result<()> {
        let line = message_to_line(message)? + "\n";
        let mut stream = self.0.as_ref();
        let sent = stream.write_all(line.as_bytes());
        if sent.is_err() {
            // Échoue si le client est déjà parti : il n'y a alors plus rien à fermer.
            let _ = stream.shutdown(Shutdown::Both);
        }
        sent
    }
}

/// Ligne reçue d'un client, déjà lue par `parse_message`.
#[derive(Debug)]
pub struct Request {
    pub client: Client,
    pub message: Result<IncomingMessage, OutgoingMessage>,
}

/// Démarre le serveur et renvoie la file des messages reçus, dans leur ordre d'arrivée.
/// Échoue si le port est déjà pris.
pub fn start() -> io::Result<Receiver<Request>> {
    Ok(serve(TcpListener::bind((HOST, PORT))?))
}

fn serve(listener: TcpListener) -> Receiver<Request> {
    let (requests, received) = channel();
    thread::spawn(move || accept_clients(&listener, &requests));
    received
}

/// Accepte un client à la fois. Un second est déconnecté aussitôt, et peut réessayer plus tard.
/// Le laisser attendre serait dangereux : le système garderait ses commandes, et le robot les
/// exécuterait au départ du premier, même si le second est parti depuis longtemps.
/// D'où ce fil séparé du fil lecteur, qui ne peut rien refuser pendant qu'il attend une ligne.
fn accept_clients(listener: &TcpListener, requests: &Sender<Request>) {
    let mut reader: Option<JoinHandle<()>> = None;
    for stream in listener.incoming() {
        let client = match stream.and_then(prepare_client) {
            Ok(client) => client,
            Err(error) => {
                eprintln!("ERREUR : connexion d'un client impossible : {error}");
                continue;
            }
        };
        let is_busy = || reader.as_ref().is_some_and(|reader| !reader.is_finished());
        if is_busy() {
            thread::sleep(DEPARTURE_DELAY);
        }
        if is_busy() {
            println!("CLIENT : refusé, un autre est déjà connecté");
            continue;
        }
        println!("CLIENT : connecté");
        let requests = requests.clone();
        reader = Some(thread::spawn(move || read_requests(&client, &requests)));
    }
}

fn prepare_client(stream: TcpStream) -> io::Result<Client> {
    stream.set_write_timeout(Some(WRITE_TIMEOUT))?;
    Ok(Client(Arc::new(stream)))
}

/// Dépose chaque ligne du client dans la file, jusqu'à son départ.
/// Son départ n'arrête pas le robot : un déplacement en cours finit à son échéance.
fn read_requests(client: &Client, requests: &Sender<Request>) {
    // Des octets et non du texte : une ligne qui n'est pas en UTF-8 est refusée comme les autres
    // lignes illisibles, sans fermer la connexion.
    for line in BufReader::new(client.0.as_ref()).split(b'\n') {
        // Une erreur de lecture signifie que le client est parti brutalement.
        let Ok(line) = line else { break };
        let request = Request {
            client: client.clone(),
            message: parse_message(&String::from_utf8_lossy(&line)),
        };
        if requests.send(request).is_err() {
            // La boucle Webots est terminée.
            break;
        }
    }
    println!("CLIENT : parti");
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::command::{Command, CommandOutcome};
    use crate::protocol::Instruction;
    use std::net::SocketAddr;

    /// Largement assez pour un échange sur la même machine : l'atteindre est un échec.
    const PATIENCE: Duration = Duration::from_secs(5);
    const STOP_LINE: &[u8] = b"{\"id\":\"7\",\"command\":{\"type\":\"stop\"}}\n";

    /// Contenu de `STOP_LINE`.
    fn stop() -> IncomingMessage {
        IncomingMessage {
            id: "7".to_owned(),
            command: Instruction::Execute(Command::Stop),
        }
    }

    /// Serveur sur un port libre, choisi par le système.
    fn start_on_free_port() -> (SocketAddr, Receiver<Request>) {
        let listener = TcpListener::bind((HOST, 0)).expect("un port doit être libre");
        let address = listener.local_addr().expect("le serveur a une adresse");
        (address, serve(listener))
    }

    fn connect(address: SocketAddr) -> TcpStream {
        let stream = TcpStream::connect(address).expect("le serveur doit accepter la connexion");
        stream
            .set_read_timeout(Some(PATIENCE))
            .expect("un délai non nul est valide");
        stream
    }

    fn send_line(mut stream: &TcpStream, line: &[u8]) {
        stream.write_all(line).expect("le serveur doit être là");
    }

    #[track_caller]
    fn next_request(requests: &Receiver<Request>) -> Request {
        requests
            .recv_timeout(PATIENCE)
            .expect("une ligne envoyée doit arriver dans la file")
    }

    fn completed() -> OutgoingMessage {
        OutgoingMessage::Outcome {
            id: Some("7".to_owned()),
            outcome: CommandOutcome::Completed { executed_ms: 0 },
        }
    }

    #[test]
    fn client_receives_its_reply_on_one_line() {
        let (address, requests) = start_on_free_port();
        let stream = connect(address);
        send_line(&stream, STOP_LINE);

        let request = next_request(&requests);
        assert_eq!(Ok(stop()), request.message);
        request
            .client
            .send(&completed())
            .expect("le client est connecté");

        let mut line = String::new();
        BufReader::new(&stream)
            .read_line(&mut line)
            .expect("la réponse doit arriver");
        assert_eq!(
            "{\"id\":\"7\",\"outcome\":{\"status\":\"completed\",\"executed_ms\":0}}\n",
            line
        );
    }

    #[test]
    fn unreadable_lines_keep_connection_usable() {
        let (address, requests) = start_on_free_port();
        let stream = connect(address);
        // Du texte, une ligne vide, puis un octet interdit en UTF-8.
        for line in [&b"avance\n"[..], b"\n", b"\xFF\n"] {
            send_line(&stream, line);
            let message = next_request(&requests).message;
            assert!(message.is_err(), "{line:?} : {message:?}");
        }
        send_line(&stream, STOP_LINE);
        assert_eq!(Ok(stop()), next_request(&requests).message);
    }

    #[test]
    fn second_client_is_disconnected_and_its_commands_ignored() {
        let (address, requests) = start_on_free_port();
        let first = connect(address);
        send_line(&first, STOP_LINE);
        next_request(&requests);

        let second = connect(address);
        // Peut échouer si le serveur a déjà fermé la connexion.
        let _ = (&second).write_all(b"second\n");
        // La connexion se termine, proprement ou non : ni réponse, ni attente sans fin.
        match BufReader::new(&second).split(b'\n').next() {
            None => {}
            Some(Err(error)) if error.kind() == io::ErrorKind::ConnectionReset => {}
            other => panic!("le second client devrait être déconnecté, obtenu {other:?}"),
        }

        send_line(&first, STOP_LINE);
        assert_eq!(Ok(stop()), next_request(&requests).message);
        assert!(requests.try_recv().is_err());
    }

    #[test]
    fn client_can_connect_after_previous_one_left() {
        let (address, requests) = start_on_free_port();
        for _ in 0..3 {
            let stream = connect(address);
            send_line(&stream, STOP_LINE);
            let request = next_request(&requests);
            assert_eq!(Ok(stop()), request.message);
            drop(stream);
        }
    }

    #[test]
    fn client_that_never_reads_is_disconnected() {
        let (address, requests) = start_on_free_port();
        let stream = connect(address);
        send_line(&stream, STOP_LINE);
        let client = next_request(&requests).client;

        // Sans délai d'écriture, cette boucle ne finirait jamais.
        while client.send(&completed()).is_ok() {}
        assert!(client.send(&completed()).is_err());
    }
}
