import struct

TCP_PORT = 6969
HTTP_PORT = 80   # Status-Endpoint: http://morse-server.de/ (Port < 1024 -> braucht root/CAP_NET_BIND_SERVICE)
JOURNAL_UNIT = "morse-server.service"   # systemd-Unit, deren Journal unter /log angezeigt wird
STATE_FILE = "/var/lib/morse-server/state.json"   # persistenter Zustand (überlebt Neustarts)

# Status-Codes (müssen zum esp32-client passen)
STATUS_KEEPALIVE = 0   # Verbindung am Leben halten
STATUS_MESSAGE   = 1   # normale Morse-Nachricht (Broadcast)
STATUS_ACK       = 2   # Bestätigung; Bedeutung je Richtung:
                       #   Client -> Server : Zustell-ACK (msg_id = server_msg_id)
                       #   Server -> Client : Annahme-ACK (msg_id = client_msg_id)
STATUS_TEST     = 3   # Server-Check: zurücksenden statt broadcasten
STATUS_REGISTER  = 4   # Registrierung: Payload = 6-Byte-MAC

# Paket-Header: status (1 B) | msg_id (8 B) | size (2 B) | payload
HEADER = struct.Struct("!BQH")

TTL_SECONDS = 7 * 24 * 3600   # so lange offline -> MAC + Puffer vergessen
RECENT_MAX = 32               # gemerkte client_msg_id -> server_msg_id je Client

# ANSI-Farbcodes – nur für die Terminal-Ausgabe (journald/Web färben selbst).
COLORS = {
    "INFO": "\033[0m",      # normal, keine Farbe
    "WARNING": "\033[33m",  # gelb
    "ERROR": "\033[31m",    # rot
    "RESET": "\033[0m",
}
