# LC102 capacitor and inductor tester

A small Python program that runs capacitor and inductor tests on a
Sencore LC102 through the IB78 FPGA interface.

![Capacitor mode](window_cap.png)

![Inductor mode](window_ind.png)

## Requirements

Python 3 with tkinter (included in most Python installations), plus:

    pip install FreeSimpleGUI pyserial

FreeSimpleGUI is a free continuation of PySimpleGUI with the same API; it
is licensed under the LGPL v3 or later. It is installed separately and not
part of this repository, so this program stays under the MIT licence.

## Use

1. Set `PORT` at the top of `lc102_ib78.py` to the Alhambra II's serial
   port, for example `/dev/tty.usbserial-…` on macOS or `COM5` on Windows.
2. Run `python3 lc102_ib78.py`.
3. In the **Test** frame, choose **Capacitor** or **Inductor**. The
   settings of the other mode are greyed out.
4. Fill in the settings, choose a test type (or tick **Run all tests**),
   tick **Zero checked** once the instrument has been zeroed, and press
   **Test**.

A plain number gets the default unit: `10` becomes 10V in the voltage box,
`100` becomes 100UF, `470` becomes 470UH, and `10` becomes 10+% or 10-% in
the tolerance boxes. A wrong unit, such as `100V` in the capacitance box,
is reported in the status field and nothing is sent.

Results appear as they arrive, with units and the instrument's G/B flag
(probably good/bad); the ringer test shows the number of rings. The console
shows each command with its reply, with time stamps.

### Commands sent

| Test | Commands |
|---|---|
| Capacitor tests | type, voltage, value, tolerances (not for leakage tests), test code |
| Inductance (IND) | type, value, IND |
| Ringer (RIN) | type, RIN (a value gives ERR 03) |

### Safety: 0V

The working voltage is set to 0V:

- at the end of every capacitor test sequence (done, error or Stop), and
- whenever the program ends after capacitor mode was used: Exit, closing
  the window, Ctrl+C, an error in the program, or the system ending it.

It cannot be sent if the program is killed outright, the PC crashes, the
USB cable is pulled or the PC loses power; the instrument then keeps the
last voltage that was set.

## Settings at the top of the file

| Setting | Default | Meaning |
|---|---|---|
| `REPLY_TIMEOUT` | 10 s | wait for NFC/ERR after a setting |
| `RESULT_TIMEOUT` | 30 s | wait for a measurement result |
| `CMD_GAP` | 0.5 s | pause after each reply before the next command |
| `SEND_CPO_AT_END` | True | send CPO when a sequence ends |

## How it talks to the instrument

- The serial port runs at 115200 baud, 8N1, with XON/XOFF flow control.
- The LC102 repeats its latest status or reading line for as long as it is
  allowed to send. The program therefore switches the FPGA's "always
  listen" mode on with DC2 (Ctrl-R) when a test starts, and off with SI
  (Ctrl-O) after the final CPO. Neither character reaches the instrument.
- For each command, older lines are dropped first. A setting counts as
  accepted when NFC arrives; a test is finished when a line with its name
  arrives, for example `CAP00090.6E-06G`. ERR stops the sequence and the
  error is shown in words (for example `ERR 06`: invalid IEEE command).
- A background thread reads the port, so the window keeps updating while a
  test runs.
