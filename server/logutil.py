"""Erzeugen und Formatieren der Log-Ausgabe"""

import config
import sys
from datetime import datetime
from enum import Enum

# ANSI-Farbcodes - nur für die Terminal-Ausgabe (journal/Web färben selbst).
COLORS = {
    "INFO":     "\033[0m",  # normal, keine Farbe
    "WARNING":  "\033[33m", # gelb
    "ERROR":    "\033[31m", # rot
    "RESET":    "\033[0m",
}

class LogLevel(Enum):
    INFO = "INFO"
    WARNING = "WARNING"
    ERROR = "ERROR"

INFO = LogLevel.INFO
WARNING = LogLevel.WARNING
ERROR = LogLevel.ERROR

def fmt_mac(mac):
    """Formatiert 6 MAC-Bytes als 'aa:bb:cc:dd:ee:ff'."""
    return ":".join(f"{b:02x}" for b in mac)

def fmt_duration(seconds):
    """Formatiert Sekunden als kompakte, lesbare Dauer (s/min/h/d)."""
    seconds = int(seconds)
    if seconds < 60:
        return f"{seconds} s"
    minutes, sec = divmod(seconds, 60)
    if minutes < 60:
        return f"{minutes} min {sec} s"
    hours, minutes = divmod(minutes, 60)
    if hours < 24:
        return f"{hours} h {minutes} min"
    days, hours = divmod(hours, 60)
    return f"{days} d {hours} h"

def log(message="", level=INFO, direction=None, event=None, mac=None, msg_id=None, length=None):
    """Eine konsistente Log-Zeile: Zeitstempel, Level, optionale Protokoll-Spalten
    
    Alle Ausgaben haben denselben Aufbau, damit Terminal, systemd-Journal und
    die Online-/log-Seite identisch und greppbar sind. Protokoll-Events
    (RECV/SEND) füllen die Spalten direction/event/mac/msg_id/length, reine
    Statusmeldungen lassen sie leer (werden als '-' ausgegeben).
    """
    ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
    lvl = level.value if isinstance(level, LogLevel) else str(level)

    dir_s = direction or "-"
    ev_s = event or "-"
    mac_s = fmt_mac(mac) if mac is not None else "-"
    mid_s = str(msg_id) if msg_id is not None else "-"
    len_s = str(length) if length is not None else "-"

    # Farben nur im interaktiven Terminal. Im systemd-Journal wären die
    # ANSI-Codes nur Müll – die Webseite färbt selbst per Level ein.
    if sys.stdout.isatty():
        color = COLORS.get(lvl,"")
        reset = COLORS["RESET"]
    else:
        color = reset = ""
    
    line = (f"{ts}  {color}{lvl:<9}{reset}  {dir_s:<4} {ev_s:<14} {mac_s:<17} "
            f"{mid_s:<8} {len_s:<8} {message}")
    print(line.rstrip())

def log_event(direction, event, mac=None, msg_id=None, length=None, note=""):
    """Bildet einen Protokoll-Event auf die konsistente Log-Zeile ab

    'event' == 'ERROR' wird auf Level ERROR gehoben (die Beschreibung steht
    bereits in 'note'); alle übrigen Events laufen als INFO.
    """
    level = ERROR if event == "ERROR" else INFO
    ev = None if event == "ERROR" else event
    log(note, level=level, direction=direction, event=ev, mac=mac, msg_id=msg_id, length=length)
    return
