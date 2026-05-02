import serial
import time

# Vérif : en bougeant un seul joystick, les 6 premiers nombres de la ligne
# doivent changer deux par deux (J1→a1,a2 ; J2→a3,a4). Si a3=a1 et a4=a2,
# le 2e joystick n’est pas sur les bons fils (VRX/VRY → GPIO 32 et 33).
# ---------------------------------------------------------------------------
# Deux façons de recevoir les données de la manette (ESP32) :
#
# 1) "usb" (recommandé) — même câble USB que dans l'IDE (ex. COM3 = CP210x).
#    Ferme le Moniteur série de l'IDE avant de lancer ce script.
#
# 2) "bt" — port série sortant Bluetooth (ex. COM5 dans « Ports COM »).
# ---------------------------------------------------------------------------
SOURCE = "usb"

ESP32_USB_PORT = "COM4"
BLUETOOTH_PORT = "COM5"
ARDUINO_PORT = "COM3"

BAUD_MANETTE = 115200
BAUD_ARDUINO = 9600


def open_port(name: str, baud: int):
    try:
        return serial.Serial(name, baud, timeout=0.1)
    except serial.SerialException as e:
        print(f"\nImpossible d'ouvrir {name!r} ({baud} baud) : {e}")
        if "refus" in str(e).lower() or "denied" in str(e).lower() or "13" in str(e):
            print(
                "  → Un autre programme utilise ce port : ferme le Moniteur série Arduino,\n"
                "    l’IDE sur ce COM, PuTTY, un autre terminal, puis réessaie.\n"
                "  → Vérifie dans Gestionnaire de périphériques → Ports (COM) que c’est le bon port."
            )
        raise SystemExit(1) from e


if SOURCE == "usb":
    manette = open_port(ESP32_USB_PORT, BAUD_MANETTE)
    print(f"=== Bridge : manette ESP32 sur USB ({ESP32_USB_PORT}) → Arduino ===")
else:
    manette = open_port(BLUETOOTH_PORT, BAUD_MANETTE)
    print(f"=== Bridge : manette ESP32 sur Bluetooth ({BLUETOOTH_PORT}) → Arduino ===")

arduino = open_port(ARDUINO_PORT, BAUD_ARDUINO)
time.sleep(2)

print("Bouge les joysticks / boutons (Ctrl+C pour quitter).\n")

try:
    while True:
        if manette.in_waiting > 0:
            line = manette.readline().decode("utf-8", errors="ignore").strip()
            if line:
                print(f"Reçu → [{line}]")
                arduino.write((line + "\n").encode("utf-8"))
                if " " in line and not line.startswith("RESET"):
                    try:
                        values = list(map(int, line.split()))
                        if len(values) >= 9:
                            a1, a2, a3, a4, a5, a6, g, r, spd = values[:9]
                            print(
                                f"  6 axes {a1},{a2},{a3} | {a4},{a5},{a6} "
                                f"pince={g} rst={r} spd={spd}"
                            )
                        elif len(values) >= 7:
                            print(f"  (ancien format 7 vals) {values[:7]}")
                    except ValueError as e:
                        print("  Parsing:", e)
        time.sleep(0.02)
except KeyboardInterrupt:
    print("\nBridge arrêté.")
finally:
    try:
        manette.close()
    except Exception:
        pass
    try:
        arduino.close()
    except Exception:
        pass