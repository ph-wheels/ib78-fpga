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

import atexit
import queue
import re
import signal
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
IND_TYPE = ["Coils","Yokes Flyback","Switching Xform"]
IND_ABRV = ["COL","YFB","SWX"]
C_T_TYPE = ["Cap Value", "Cap Leakage (Curr)", "Cap Leakage (Ohms)",
            "Dielectric Absorption", "Cap ESR"]
C_T_ABRV = ["CAP", "LKI", "LKR", "D/A", "ESR"]
I_T_TYPE = ["Ind Value","Ind Ringer"]
I_T_ABRV = ["IND","RIN"]
ALL_TESTS = C_T_ABRV + I_T_ABRV
RESULT_KEYS = {"CAP": "-CAP-", "LKI": "-LKI-", "LKR": "-LKR-",
               "D/A": "-D/A-", "ESR": "-ESR-", "IND": "-IND-", "RIN": "-RIN-"}
UNITS = {"CAP": "F", "LKI": "A", "LKR": "Ω", "D/A": "%", "ESR": "Ω", "IND": "H"}

# input boxes of each mode, for checking and for greying out the other mode
CAP_FIELDS = ("volt", "value", "tol_plus", "tol_minus")
IND_FIELDS = ("ind_value",)
CAP_KEYS = ("cap_type", "c_t_type") + CAP_FIELDS
IND_KEYS = ("ind_type", "i_t_type") + IND_FIELDS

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


UNIT_OK = {"volt": ["V"], "value": ["PF", "UF", "F"], "ind_value": ["UH", "MH", "H"],
           "tol_plus": ["+%"], "tol_minus": ["-%"]}
DEFAULT_UNIT = {"volt": "V", "value": "UF", "ind_value": "UH"}
FIELD_NAME = {"volt": "Working voltage", "value": "Capacitor value",
              "ind_value": "Induction value",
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
            return num + DEFAULT_UNIT[field], None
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
        if name == "RIN":                     # ringer: number of rings
            text = "%d rings" % round(value)
        else:
            text = eng(value, UNITS.get(name, ""))
    except ValueError:
        value = None
        text = num
    return name, value, flag, (text + "  " + flag).strip()


def build_commands(params, test):
    """Setting lines followed by the test code.
    Capacitors: type, voltage, value, tolerances (tolerances left out for
    the leakage tests). Inductors: type and value; the ringer only the type."""
    if test == "RIN":
        cmds = [params["type"]]             # the ringer takes no value: sending
                                            # one gave ERR 03 (beyond range of test)
    elif test in I_T_ABRV:
        cmds = [params["type"], params["ind_value"]]
    else:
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
        if not self.ser.is_open:
            return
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
                is_test = cmd in ALL_TESTS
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
        if params.get("mode") == "cap":
            # Safety: every capacitor sequence ends at 0V - when it is
            # done, after an error, and when it is stopped.
            link.clear_replies()
            post("-LOG-", "> 0V")
            link.send("0V")
            if link.wait_reply(REPLY_TIMEOUT, want=["NFC"]) is None:
                status += " - WARNING: no reply to 0V, check the voltage"
        if SEND_CPO_AT_END or stop_flag.is_set():
            link.send("CPO")
            link.wait_reply(REPLY_TIMEOUT, want=["CPO"])
        link.listen_off()                       # stop the stream of repeats
        post("-STATUS-", status)


# ---------------------------------------------------------------- safe shutdown
EXIT_TIMEOUT = 3.0          # s to wait for each reply while shutting down


def safe_shutdown(link, zero_volts):
    """Leave the instrument safe, whichever way the program ends:
    0V (when a capacitor test may have set a voltage), CPO, listening off.
    Listening is switched on first so the replies can be checked."""
    if link is None or not link.ser.is_open:
        return
    try:
        link.listen_on()
        time.sleep(0.2)
        link.clear_replies()
        if zero_volts:
            link.send("0V")
            if link.wait_reply(EXIT_TIMEOUT, want=["NFC"]) is None:
                print("WARNING: no reply to 0V - check the instrument's voltage")
            else:
                print("%s   0V set" % time.strftime("%H:%M:%S"))
        link.send("CPO")
        link.wait_reply(EXIT_TIMEOUT, want=["CPO"])
        link.listen_off()
        link.ser.flush()                    # make sure everything has gone out
        time.sleep(0.1)
    except Exception as e:                  # never let shutdown itself crash
        print("WARNING: shutdown problem:", e)
    finally:
        link.close()


# ---------------------------------------------------------------- window
def make_layout(sg):
    """Settings frames on the left, result frames on the right, and a test
    frame below with the Capacitor / Inductor choice. Every label in a
    frame has the same width, so the boxes line up."""
    LBL = (15, 1)
    HINT = (14, 1)
    cap_settings = [
        [sg.Text("Cap type", size=LBL),
         sg.Combo(CAP_TYPE, default_value=CAP_TYPE[0], key="cap_type",
                  readonly=True, size=(20, 1))],
        [sg.Text("Working voltage", size=LBL), sg.Input(size=(8, 1), key="volt"),
         sg.Text("0V, 1 to 999V", size=HINT)],
        [sg.Text("Capacitor value", size=LBL), sg.Input(size=(8, 1), key="value"),
         sg.Text("PF, UF or F", size=HINT)],
        [sg.Text("Tolerance +", size=LBL), sg.Input(size=(8, 1), key="tol_plus"),
         sg.Text("+%", size=HINT)],
        [sg.Text("Tolerance -", size=LBL), sg.Input(size=(8, 1), key="tol_minus"),
         sg.Text("-%", size=HINT)],
        [sg.Text("Test type", size=LBL),
         sg.Combo(C_T_TYPE, default_value=C_T_TYPE[0], key="c_t_type",
                  readonly=True, size=(20, 1))],
    ]
    ind_settings = [
        [sg.Text("Ind type", size=LBL),
         sg.Combo(IND_TYPE, default_value=IND_TYPE[0], key="ind_type",
                  readonly=True, size=(20, 1))],
        [sg.Text("Induction value", size=LBL), sg.Input(size=(8, 1), key="ind_value"),
         sg.Text("UH, MH or H", size=HINT)],
        [sg.Text("Test type", size=LBL),
         sg.Combo(I_T_TYPE, default_value=I_T_TYPE[0], key="i_t_type",
                  readonly=True, size=(20, 1))],
    ]
    RES = (20, 1)
    RLBL = (12, 1)
    cap_results = [
        [sg.Text("Capacity", size=RLBL), sg.Text("", size=RES, key="-CAP-", relief=sg.RELIEF_SUNKEN)],
        [sg.Text("Leakage I", size=RLBL), sg.Text("", size=RES, key="-LKI-", relief=sg.RELIEF_SUNKEN)],
        [sg.Text("Leakage R", size=RLBL), sg.Text("", size=RES, key="-LKR-", relief=sg.RELIEF_SUNKEN)],
        [sg.Text("Diel. absorption", size=RLBL), sg.Text("", size=RES, key="-D/A-", relief=sg.RELIEF_SUNKEN)],
        [sg.Text("ESR", size=RLBL), sg.Text("", size=RES, key="-ESR-", relief=sg.RELIEF_SUNKEN)],
    ]
    ind_results = [
        [sg.Text("Induction", size=RLBL), sg.Text("", size=RES, key="-IND-", relief=sg.RELIEF_SUNKEN)],
        [sg.Text("Ringer", size=RLBL), sg.Text("", size=RES, key="-RIN-", relief=sg.RELIEF_SUNKEN)],
    ]
    test = [
        [sg.Radio("Capacitor", "mode", default=True, key="mode_cap", enable_events=True, size=(12, 1)),
         sg.Radio("Inductor", "mode", key="mode_ind", enable_events=True, size=(12, 1)),
         sg.Checkbox("Zero checked", default=False, key="cal_oke", size=(14, 1)),
         sg.Checkbox("Run all tests", default=False, key="run_all")],
    ]
    return [
        [sg.Frame("Capacitor test settings", cap_settings, vertical_alignment="top"),
         sg.Frame("Capacitor results", cap_results, vertical_alignment="top")],
        [sg.Frame("Inductor test settings", ind_settings, vertical_alignment="top"),
         sg.Frame("Inductor results", ind_results, vertical_alignment="top")],
        [sg.Frame("Test", test, expand_x=True)],
        [sg.Button("Test", size=(8, 1)), sg.Button("Stop", size=(8, 1)),
         sg.Button("Exit", size=(8, 1)),
         sg.Text("Status", size=(6, 1), pad=((30, 5), 3)),
         sg.Text("", size=(44, 1), key="-STS-", relief=sg.RELIEF_SUNKEN)],
    ]


def set_mode(window, cap):
    """Grey out the settings of the mode that is not selected."""
    for key in CAP_KEYS:
        window[key].update(disabled=not cap)
    for key in IND_KEYS:
        window[key].update(disabled=cap)


def main():
    import FreeSimpleGUI as sg              # pip install FreeSimpleGUI (LGPL v3+)

    layout = make_layout(sg)
    window = sg.Window("LC102 - IB78 tester", layout, finalize=True)
    set_mode(window, cap=True)

    # The reader thread may not touch the window directly; it posts events.
    link = IB78Link(PORT, lambda line: window.write_event_value("-RX-", line))
    stop_flag = threading.Event()
    worker = None
    last = {"line": None, "repeats": 0}
    # cap_used: a capacitor test has run; mode_cap: capacitor mode selected.
    # Either one means 0V is sent when the program ends.
    state = {"cap_used": False, "mode_cap": True, "shut": False}

    def shutdown():
        """Runs once, from the finally block below or from atexit."""
        if state["shut"]:
            return
        state["shut"] = True
        stop_flag.set()
        if worker is not None and worker.is_alive():
            worker.join(timeout=2 * REPLY_TIMEOUT + 2)
        safe_shutdown(link, state["cap_used"] or state["mode_cap"])

    atexit.register(shutdown)               # backup if the program ends elsewhere
    def on_signal(signum, frame):           # e.g. the system closing the program
        raise SystemExit(1)
    for name in ("SIGTERM", "SIGHUP", "SIGBREAK"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), on_signal)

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

    try:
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

            elif event in ("mode_cap", "mode_ind"):
                set_mode(window, cap=values["mode_cap"])
                state["mode_cap"] = values["mode_cap"]

            elif event == "Test" and (worker is None or not worker.is_alive()):
                if not values["cal_oke"]:
                    window["-STS-"].update("Zero check the instrument first (zero & open)")
                    continue
                cap = values["mode_cap"]
                if cap:
                    params = {"mode": "cap",
                              "type": CAP_ABRV[CAP_TYPE.index(values["cap_type"])]}
                    fields = CAP_FIELDS
                    tests = C_T_ABRV if values["run_all"] else \
                        [C_T_ABRV[C_T_TYPE.index(values["c_t_type"])]]
                else:
                    params = {"mode": "ind",
                              "type": IND_ABRV[IND_TYPE.index(values["ind_type"])]}
                    fields = IND_FIELDS
                    tests = I_T_ABRV if values["run_all"] else \
                        [I_T_ABRV[I_T_TYPE.index(values["i_t_type"])]]
                problem = None
                for field in fields:
                    params[field], err = chk_fmt(values[field], field)
                    problem = problem or err
                if problem:
                    window["-STS-"].update(problem)
                    continue
                for name in (C_T_ABRV if cap else I_T_ABRV):
                    window[RESULT_KEYS[name]].update("")
                if cap:
                    state["cap_used"] = True
                stop_flag.clear()
                window["Test"].update(disabled=True)
                window["-STS-"].update("Testing...")
                worker = threading.Thread(target=run_sequence,
                                          args=(link, params, tests, post, stop_flag),
                                          daemon=True)
                worker.start()

            elif event == "Stop":
                if worker is not None and worker.is_alive():
                    stop_flag.set()                 # the sequence sends 0V, CPO and SI
                    window["-STS-"].update("Stopping")
                else:
                    if values["mode_cap"]:
                        link.send("0V")
                    link.send("CPO")
                    link.listen_off()
    finally:
        shutdown()
        window.close()


if __name__ == "__main__":
    main()