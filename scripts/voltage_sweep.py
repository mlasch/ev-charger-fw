#!/usr/bin/env python3
"""
HCS-3102 voltage sweep: 0V to 12V in 0.5V steps.

Protocol reference: https://sigrok.org/wiki/Manson_HCS-3xxx_series
All commands and replies are ASCII, terminated with \\r.

Dependencies:
  pip install pyserial

Usage:
  python hcs3102_sweep.py                  # uses DEFAULT_PORT below
  python hcs3102_sweep.py /dev/ttyUSB0     # Linux
  python hcs3102_sweep.py COM3             # Windows
"""

import sys
import time
import termios
import tty
import serial

# ── Configuration ─────────────────────────────────────────────────────────────

DEFAULT_PORT = "/dev/ttyUSB0"
BAUD_RATE    = 9600
VOLT_START   = 1.0
VOLT_END     = 12.0
VOLT_STEP    = 0.5

# ── Serial helpers ─────────────────────────────────────────────────────────────

def send_cmd(ser: serial.Serial, cmd: str) -> str:
    """
    Send a command and read until OK\\r is received (or timeout).
    The device always terminates its reply with OK\\r.
    """
    ser.reset_input_buffer()
    print("cmd", cmd)
    ser.write((cmd + "\r").encode("ascii"))

    response = b""
    deadline = time.time() + 2.0
    while time.time() < deadline:
        response += ser.read(ser.in_waiting or 1)
        if b"OK" in response:
            print(response)
            break

    return response.decode("ascii", errors="ignore").strip()


def set_voltage(ser: serial.Serial, volts: float) -> None:
    """
    Set output voltage. Command: VOLTnnn\\r where nnn encodes nn.n
    Examples: 5.0V -> VOLT050,  12.0V -> VOLT120,  0.5V -> VOLT005
    """
    cmd = f"VOLT{round(volts * 10):03d}"
    send_cmd(ser, cmd)


def read_display(ser: serial.Serial) -> tuple[float, float]:
    """
    Query actual output. Command: GETD\\r
    Reply: VVVVCCCCS\\rOK\\r
      VVVV = voltage * 100  (e.g. 0500 = 5.00 V)
      CCCC = current * 100  (e.g. 0023 = 0.23 A)
      S    = mode (0=CV, 1=CC)
    """
    raw = send_cmd(ser, "GETD")
    data = raw.replace("OK", "").strip()
    if len(data) >= 8:
        try:
            voltage = int(data[0:4]) / 100.0
            current = int(data[4:8]) / 100.0
            return voltage, current
        except ValueError:
            pass
    return float("nan"), float("nan")


def output_on(ser: serial.Serial) -> None:
    send_cmd(ser, "SOUT0")   # 0 = output ON


def output_off(ser: serial.Serial) -> None:
    send_cmd(ser, "SOUT1")   # 1 = output OFF


# ── Terminal helper ───────────────────────────────────────────────────────────

def wait_for_keypress(prompt: str) -> str:
    """Print prompt, block until any key is pressed, return the key."""
    print(prompt, end="", flush=True)
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        ch = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
    print()
    return ch


# ── Main sweep ────────────────────────────────────────────────────────────────

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_PORT

    steps = []
    v = VOLT_START
    while v <= VOLT_END + 1e-9:
        steps.append(round(v, 1))
        v += VOLT_STEP

    print(f"Connecting to HCS-3102 on {port} ...")
    with serial.Serial(port, BAUD_RATE, timeout=1) as ser:
        time.sleep(0.5)

        output_on(ser)
        print("Output enabled.\n")
        print(f"{'Step':>5}  {'Target':>8}  {'Actual V':>10}  {'Actual A':>10}")
        print("-" * 50)

        results = []

        for i, target in enumerate(steps):
            key = ""

            while key not in ("n", "q"):
                key = wait_for_keypress(
                    f"  [{i+1:2d}/{len(steps)}]  Set: {target:5.1f} V  "
                    f"— any key to continue, q to quit: "
                )

            set_voltage(ser, target)
            time.sleep(0.2)

            actual_v, actual_a = read_display(ser)

            results.append((target, actual_v, actual_a))

            if key.lower() == "q":
                print("Aborted by user.")
                break

        set_voltage(ser, 1.0)   # ramp to minimum before disabling
        output_off(ser)
        print("\nOutput disabled. Sweep complete.\n")

        print(f"{'Target (V)':>12}  {'Actual V':>10}  {'Actual A':>10}")
        print("-" * 38)
        for target, v, a in results:
            print(f"{target:12.1f}  {v:10.2f}  {a:10.3f}")


if __name__ == "__main__":
    main()
