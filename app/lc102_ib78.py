"""
LC102 capacitor tests through the IB78 FPGA interface (USB serial).

Requires: pip install FreeSimpleGUI pyserial

Changes from the first version:
  - DC2 / SI switch the FPGA's "always listen" mode on during a test
    sequence and off after it, so the LC102's repeated status lines stop.
  - A background thread reads the serial port all the time and hands each
    complete line to the window, so results appear as soon as they arrive.
  - Commands are sent one at a time, and each one waits for the
    instrument's reply (NFC, ERR or a result) instead of a fixed 1.5 s sleep.
    The window stays responsive while a test runs.
  - Every received line is removed from the buffer after it is handled,
    including ERR and unknown lines (an ERR line used to stay in the buffer).
  - CR and LF are stripped from replies; results are split into value and
    flag, and shown with units.
"""

import queue
import re
import threading
import time

import serial

# ---------------------------------------------------------------- settings
PORT = "/dev/tty.usbserial-11201"
BAUD = 115200
EOL = "\r"                  # the FPGA turns CR (or LF) into CR LF for the instrument
REPLY_TIMEOUT = 10.0        # s to wait for NFC / ERR after a setting; after
                            # LKR and D/A the LC102 takes ~6 s to answer
RESULT_TIMEOUT = 30.0       # s to wait for a measurement result
CMD_GAP = 0.5               # s pause after each reply before the next command;
                            # the first version used 1.5 s. If the instrument
                            # answers ERR 06 to a test command, try a longer gap
SEND_CPO_AT_END = True      # send CPO when a test sequence finishes
                            # (CPO is what your Stop button sends; it should end
                            #  the repeated measurement)

CAP_TYPE = ["Aluminum Lytics", "Double Layer Lytics", "Tantalum Caps",
            "Ceramic Caps", "All Other Caps"]
CAP_ABRV = ["ALM", "DBL", "TAN", "CER", "AOC"]
TST_TYPE = ["Cap Value", "Cap Leakage (Curr)", "Cap Leakage (Ohms)",
            "Dielectric Absorption", "Cap ESR"]
TST_ABRV = ["CAP", "LKI", "LKR", "D/A", "ESR"]
RESULT_KEYS = {"CAP": "-CAP-", "LKI": "-LKI-", "LKR": "-LKR-",
               "D/A": "-D/A-", "ESR": "-ESR-"}
UNITS = {"CAP": "F", "LKI": "A", "LKR": "Ω", "D/A": "%", "ESR": "Ω"}

ERR_MSG = ["Component Type selection error",
           "Entered value beyond range of unit",
           "Entered value beyond range of test",
           "Value beyond zeroing limit",
           "No Voltage entered",
           "Invalid IEEE command",
           "Component out of test range"]


# ---------------------------------------------------------------- helpers
def err_txt(line):
    """'ERR 06' -> 'Invalid IEEE command'"""
    try:
        code = int(line[4:6])
        return ERR_MSG[code - 1]
    except (ValueError, IndexError):
        return "Unknown error: " + line


UNIT_OK = {"volt": ["V"], "value": ["PF", "UF", "F"],
           "tol_plus": ["+%"], "tol_minus": ["-%"]}
FIELD_NAME = {"volt": "Working Voltage", "value": "Capacitor value",
              "tol_plus": "Tolerance +", "tol_minus": "Tolerance -"}


def chk_fmt(text, field):
    """Returns (command, None) or (None, error text).
    A plain number gets the field's unit; a number with the wrong unit is
    refused instead of being sent (e.g. '100V' in the capacitance box)."""
    t = text.strip().upper().replace(" ", "")
    if not t:
        return "", None
    m = re.fullmatch(r"([+-]?)(\d+(?:\.\d*)?|\.\d+)([A-Z%+-]*)", t)
    if not m:
        return None, "%s: '%s' is not a number" % (FIELD_NAME[field], text.strip())
    sign, num, unit = m.groups()
    if field.startswith("tol"):
        want = "+%" if field == "tol_plus" else "-%"
        if unit in ("", "%", want) and sign in ("", want[0]):
            return num + want, None
    else:
        if sign:
            return None, "%s: no sign allowed" % FIELD_NAME[field]
        if unit == "":
            return num + UNIT_OK[field][0 if field == "volt" else 1], None
        if unit in UNIT_OK[field]:
            return num + unit, None
    return None, "%s: use %s" % (FIELD_NAME[field], " or ".join(UNIT_OK[field]))


def eng(value, unit):
    """90.6e-6, 'F' -> '90.6 µF'"""
    if value == 0:
        return "0 " + unit
    prefixes = [(1e9, "G"), (1e6, "M"), (1e3, "k"), (1, ""), (1e-3, "m"),
                (1e-6, "µ"), (1e-9, "n"), (1e-12, "p")]
    for factor, p in prefixes:
        if abs(value) >= factor:
            return "%.3g %s%s" % (value / factor, p, unit)
    return "%.3g %s" % (value, unit)


def parse_result(line):
    """'CAP00090.7E-06G' -> ('CAP', 9.07e-05, 'G', '90.7 µF  G')
    The value follows the name directly; the last letter (G/B) is a flag.
    A value of 8888 (as in 'LKR  8888.E+00') is shown as no valid reading:
    probably out of range."""
    name = line[:3]
    rest = line[3:].strip()
    flag = rest[-1] if rest and rest[-1].isalpha() else ""
    num = rest[:-1] if flag else rest
    if num.lstrip("0").startswith("8888"):
        return name, None, flag, ("8888 (out of range?)  " + flag).strip()
    try:
        value = float(num)
        text = eng(value, UNITS.get(name, ""))
    except ValueError:
        value = None
        text = num
    return name, value, flag, (text + "  " + flag).strip()


def build_commands(params, test):
    """Setting lines followed by the test code. Tolerances are left out for
    the leakage tests, as the first version intended."""
    cmds = [params["type"], params["volt"], params["value"]]
    if test not in ("LKI", "LKR"):
        cmds += [params["tol_plus"], params["tol_minus"]]
    cmds = [c for c in cmds if c]          # no empty lines
    return cmds + [test]


# ---------------------------------------------------------------- serial link
class IB78Link:
    """Reads lines in a background thread. Each line goes to `on_line` (for
    the window) and to a queue that the test sequence waits on."""

    def __init__(self, port, on_line):
        self.ser = serial.Serial(port=port, baudrate=BAUD, bytesize=8,
                                 parity="N", stopbits=1, xonxoff=True,
                                 timeout=0.05)
        self.ser.reset_input_buffer()          # drop old replies
        self.ser.write(b"\x0f")                # SI: make sure "always listen" is off
        self.on_line = on_line
        self.replies = queue.Queue()
        self._run = True
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def _reader(self):
        buf = b""
        while self._run:
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException:
                break
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                if line:
                    self.replies.put(line)
                    self.on_line(line)

    def send(self, text):
        self.ser.write((text + EOL).encode("ascii"))

    # The LC102 repeats its latest reading or status line for as long as it
    # is allowed to send. DC2 (Ctrl-R) tells the FPGA to pass every line on
    # at once; SI (Ctrl-O) switches that off, so the instrument waits, as it
    # did with the original IB78. Neither character reaches the instrument.
    def listen_on(self):
        self.ser.write(b"\x12")

    def listen_off(self):
        self.ser.write(b"\x0f")

    def clear_replies(self):
        """Empty the reply queue; returns the lines that were in it."""
        lines = []
        while True:
            try:
                lines.append(self.replies.get_nowait())
            except queue.Empty:
                return lines

    def wait_reply(self, timeout, want=None):
        """Next reply line, or None after `timeout` seconds. With `want`,
        skip lines that do not start with one of those prefixes (or ERR)."""
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return None
            try:
                line = self.replies.get(timeout=left)
            except queue.Empty:
                return None
            if want is None or line.startswith("ERR") or line[:3] in want:
                return line

    def close(self):
        self._run = False
        self._thread.join(timeout=1)
        self.ser.close()


# ---------------------------------------------------------------- test sequence
def run_sequence(link, params, tests, post, stop_flag):
    """Runs in its own thread. `post(event, text)` reports to the window."""
    link.listen_on()
    time.sleep(0.3)
    link.clear_replies()                        # drop stale lines
    status = "Done"
    prev = None
    try:
        for test in tests:
            for cmd in build_commands(params, test):
                if stop_flag.is_set():
                    status = "Stopped"
                    return
                # The LC102 keeps repeating its status line, so the queue
                # holds old copies. Empty it, so that only a line arriving
                # after this command counts as its reply; an ERR among the
                # old lines is a late answer to the previous command.
                stale = link.clear_replies()
                late_err = [l for l in stale if l.startswith("ERR")]
                if late_err and prev is not None:
                    status = err_txt(late_err[0]) + " (after " + prev + ")"
                    return
                post("-LOG-", "> " + cmd)
                link.send(cmd)
                prev = cmd
                is_test = cmd in TST_ABRV
                # A setting is answered by NFC (or ERR); a test by its result.
                # Other lines in between are repeats and are skipped here
                # (the window still shows them).
                reply = link.wait_reply(RESULT_TIMEOUT if is_test else REPLY_TIMEOUT,
                                        want=[cmd] if is_test else ["NFC"])
                if reply is None:
                    if is_test:
                        status = "No result for " + cmd
                        return
                    continue                    # setting without a reply: go on
                if reply.startswith("ERR"):
                    status = err_txt(reply) + " (after " + cmd + ")"
                    return
                time.sleep(CMD_GAP)
    finally:
        if SEND_CPO_AT_END or stop_flag.is_set():
            link.send("CPO")
            link.wait_reply(REPLY_TIMEOUT, want=["CPO"])
        link.listen_off()                       # stop the stream of repeats
        post("-STATUS-", status)


# ---------------------------------------------------------------- window
def make_layout(sg):
    """Two framed columns: settings on the left, results on the right.
    Every label in a column has the same width, so the boxes line up."""
    LBL = (15, 1)
    settings = [
        [sg.Text("Cap type", size=LBL),
         sg.Combo(CAP_TYPE, default_value=CAP_TYPE[0], key="cap_type",
                  readonly=True, size=(20, 1))],
        [sg.Text("Working voltage", size=LBL), sg.Input(size=(8, 1), key="volt"),
         sg.Text("0V, 1 to 999V", size=(14, 1))],
        [sg.Text("Capacitor value", size=LBL), sg.Input(size=(8, 1), key="value"),
         sg.Text("PF, UF or F", size=(14, 1))],
        [sg.Text("Tolerance +", size=LBL), sg.Input(size=(8, 1), key="tol_plus"),
         sg.Text("+%", size=(14, 1))],
        [sg.Text("Tolerance -", size=LBL), sg.Input(size=(8, 1), key="tol_minus"),
         sg.Text("-%", size=(14, 1))],
        [sg.Text("Test type", size=LBL),
         sg.Combo(TST_TYPE, default_value=TST_TYPE[0], key="tst_type",
                  readonly=True, size=(20, 1))],
        [sg.Checkbox("Calibrated", default=False, key="cal_oke"),
         sg.Checkbox("Run all tests", default=False, key="run_all")],         
        #[sg.Text("", size=LBL), sg.Checkbox("Run all tests", default=False, key="run_all")],
    ]
    RES = (20, 1)
    results = [
        [sg.Text("Capacity", size=(12, 1)), sg.Text("", size=RES, key="-CAP-", relief=sg.RELIEF_SUNKEN)],
        [sg.Text("Leakage I", size=(12, 1)), sg.Text("", size=RES, key="-LKI-", relief=sg.RELIEF_SUNKEN)],
        [sg.Text("Leakage R", size=(12, 1)), sg.Text("", size=RES, key="-LKR-", relief=sg.RELIEF_SUNKEN)],
        [sg.Text("Diel. absorption", size=(12, 1)), sg.Text("", size=RES, key="-D/A-", relief=sg.RELIEF_SUNKEN)],
        [sg.Text("ESR", size=(12, 1)), sg.Text("", size=RES, key="-ESR-", relief=sg.RELIEF_SUNKEN)],
    ]
    return [
        [sg.Frame("Capacitor test settings", settings, vertical_alignment="top"),
         sg.Frame("Measurement results", results, vertical_alignment="top")],
        [sg.Button("Test", size=(8, 1)), sg.Button("Stop", size=(8, 1)),
         sg.Button("Exit", size=(8, 1)),
         sg.Text("Status", size=(6, 1), pad=((30, 5), 3)),
         sg.Text("", size=(44, 1), key="-STS-", relief=sg.RELIEF_SUNKEN)],
    ]


def main():
    import FreeSimpleGUI as sg              # pip install FreeSimpleGUI (LGPL v3+)

    layout = make_layout(sg)
    window = sg.Window("LC102 - IB78 tester", layout, finalize=True)

    # The reader thread may not touch the window directly; it posts events.
    link = IB78Link(PORT, lambda line: window.write_event_value("-RX-", line))
    stop_flag = threading.Event()
    worker = None
    last = {"line": None, "repeats": 0}

    def log(text):
        if last["repeats"]:
            print("           (repeated %d times)" % last["repeats"])
            last["repeats"] = 0
        print("%s %s" % (time.strftime("%H:%M:%S"), text))

    def log_rx(line):                           # identical lines only counted
        if line == last["line"]:
            last["repeats"] += 1
        else:
            log("< " + line)
            last["line"] = line

    def post(event, text):
        window.write_event_value(event, text)

    while True:
        event, values = window.read()
        if event in (sg.WIN_CLOSED, "Exit"):
            break

        if event == "-RX-":                     # a line from the instrument
            line = values[event]
            log_rx(line)
            if line[:3] in RESULT_KEYS:
                name, value, flag, text = parse_result(line)
                window[RESULT_KEYS[name]].update(text)
            elif line.startswith("ERR"):
                window["-STS-"].update(err_txt(line))

        elif event == "-STATUS-":
            log("  status: " + values[event])
            last["line"] = None
            window["-STS-"].update(values[event])
            window["Test"].update(disabled=False)

        elif event == "-LOG-":
            log(values[event])
            last["line"] = None                 # show the reply to this command

        elif event == "Test" and (worker is None or not worker.is_alive()):
            if values["cal_oke"]:
                for key in RESULT_KEYS.values():
                    window[key].update("")
                params = {"type": CAP_ABRV[CAP_TYPE.index(values["cap_type"])]}
                problem = None
                for field in ("volt", "value", "tol_plus", "tol_minus"):
                    params[field], err = chk_fmt(values[field], field)
                    problem = problem or err
                if problem:
                    window["-STS-"].update(problem)
                    continue
                tests = TST_ABRV if values["run_all"] else \
                    [TST_ABRV[TST_TYPE.index(values["tst_type"])]]
                stop_flag.clear()
                window["Test"].update(disabled=True)
                window["-STS-"].update("Testing...")
                worker = threading.Thread(target=run_sequence,
                                          args=(link, params, tests, post, stop_flag),
                                          daemon=True)
                worker.start()
            else:
                status = "Calibrate instrument !! (Zero & Open)"
                post("-STATUS-", status)

        elif event == "Stop":
            if worker is not None and worker.is_alive():
                stop_flag.set()                 # the sequence sends CPO and SI
                window["-STS-"].update("Stopping")
            else:
                link.send("CPO")
                link.listen_off()

    stop_flag.set()
    if worker is not None:
        worker.join(timeout=REPLY_TIMEOUT + 1)
    link.send("CPO")
    link.listen_off()
    time.sleep(0.2)
    link.close()
    window.close()


if __name__ == "__main__":
    main()
