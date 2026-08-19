import collections
import math
import struct
import sys
import threading
import time

import serial
from dash import Dash, Input, Output, State, ctx, dcc, html
import plotly.graph_objects as go

SERIAL_PORT = "/dev/ttyACM0"
BAUD_RATE = 115_200
HISTORY = 200

_lock = threading.Lock()
_ts: collections.deque[float] = collections.deque(maxlen=HISTORY)
_accel: list[collections.deque[float]] = [collections.deque(maxlen=HISTORY) for _ in range(3)]
_mag: list[collections.deque[float]] = [collections.deque(maxlen=HISTORY) for _ in range(3)]
_gyro: list[collections.deque[float]] = [collections.deque(maxlen=HISTORY) for _ in range(3)]
_roll: collections.deque[float] = collections.deque(maxlen=HISTORY)
_pitch: collections.deque[float] = collections.deque(maxlen=HISTORY)
_yaw: collections.deque[float] = collections.deque(maxlen=HISTORY)
_quat_latest: list[float] = [1.0, 0.0, 0.0, 0.0]  # w, x, y, z
_temp: collections.deque[float] = collections.deque(maxlen=HISTORY)
_state: int = 0
_fault_flags: int = 0
_seq_num: int = 0

_serial_lock = threading.Lock()
_serial_handle: serial.Serial | None = None

_cmd_lock = threading.Lock()
_next_cmd_seq: int = 0
_cmd_queue: collections.deque[dict] = collections.deque(maxlen=50)

_CMD_VARIANTS = {"EnterSafeMode": 0, "RecoverSafeMode": 1, "ClearFaults": 2}

# From states.csv
_STATE_NAMES = {0: "Boot", 1: "Nominal", 2: "SafeMode"}
_STATE_COLORS = {0: "#f0a500", 1: "#2ecc71", 2: "#e74c3c"}

# From fault_flags.csv
_FAULT_DEFS = [
    (0, "OVERHEAT"),
    (1, "UNDERTEMP"),
    (2, "IMU_DROPOUT"),
    (3, "IMU_INIT_FAIL"),
    (4, "THERMISTOR_DROPOUT"),
]


def _cobs_decode(frame: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(frame):
        code = frame[i]
        i += 1
        for _ in range(1, code):
            out.append(frame[i])
            i += 1
        if code < 0xFF:
            out.append(0x00)
    if out:
        out.pop()  # strip trailing implicit 0x00 added after last block
    return bytes(out)


def _read_uvarint(data: bytes, pos: int) -> tuple[int, int]:
    """Decode a postcard unsigned varint (u32)."""
    val = shift = 0
    while True:
        b = data[pos]
        pos += 1
        val |= (b & 0x7F) << shift
        shift += 7
        if not (b & 0x80):
            break
    return val, pos


def _read_i16(data: bytes, pos: int) -> tuple[int, int]:
    """Decode a postcard zigzag-varint i16."""
    val, pos = _read_uvarint(data, pos)
    return (val >> 1) ^ -(val & 1), pos


def _read_cmd_status(data: bytes, pos: int) -> tuple[tuple[str, int | None], int]:
    """Decode a firmware CmdStatus: None | Ok(u32) | Rejected(u32)."""
    variant, pos = _read_uvarint(data, pos)
    if variant == 0:
        return ("none", None), pos
    seq, pos = _read_uvarint(data, pos)
    return (("ok" if variant == 1 else "rejected"), seq), pos


def _write_uvarint(val: int) -> bytes:
    """Encode a postcard unsigned varint (u32)."""
    out = bytearray()
    while True:
        b = val & 0x7F
        val >>= 7
        if val:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


def _cobs_encode(data: bytes) -> bytes:
    """Inverse of _cobs_decode (same trailing-zero-stripped convention)."""
    out = bytearray([0])
    code_idx = 0
    code = 1
    for byte in data:
        if byte == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(byte)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    return bytes(out)


def _encode_command_frame(seq: int, variant: int, payload: int | None) -> bytes:
    """postcard-encode a firmware CommandFrame { seq: u32, cmd: Command }."""
    buf = bytearray()
    buf += _write_uvarint(seq)
    buf += _write_uvarint(variant)
    if payload is not None:
        buf += _write_uvarint(payload)
    return bytes(buf)


# BNO055 output scales (unit_sel defaults: m/s², µT, dps)
_ACCEL_SCALE = 1 / 100   # LSB → m/s²
_MAG_SCALE   = 1 / 16    # LSB → µT
_GYRO_SCALE  = 1 / 16    # LSB → °/s
_QUAT_SCALE  = 1 / 16384 # LSB → unit quaternion component


def _quat_to_euler(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    roll  = math.degrees(math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2*(w*y - z*x)))))
    yaw   = math.degrees(math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)))
    return roll, pitch, yaw


def _parse(raw: bytes) -> dict | None:
    try:
        pos = 0
        seq_num, pos = _read_uvarint(raw, pos)
        timestamp_us, pos = _read_uvarint(raw, pos)
        state, pos = _read_uvarint(raw, pos)
        fault_flags, pos = _read_uvarint(raw, pos)

        accel: list[float] = []
        mag: list[float] = []
        gyro: list[float] = []
        for group, scale in ((accel, _ACCEL_SCALE), (mag, _MAG_SCALE), (gyro, _GYRO_SCALE)):
            for _ in range(3):
                v, pos = _read_i16(raw, pos)
                group.append(v * scale)
        quat: list[float] = []
        for _ in range(4):
            v, pos = _read_i16(raw, pos)
            quat.append(v * _QUAT_SCALE)
        (temp_c,) = struct.unpack_from("<f", raw, pos)
        pos += 4
        cmd_status, pos = _read_cmd_status(raw, pos)
        return {
            "seq_num": seq_num,
            "timestamp_us": timestamp_us,
            "state": state,
            "fault_flags": fault_flags,
            "accel": accel,
            "mag": mag,
            "gyro": gyro,
            "quat": quat,
            "temp_c": temp_c,
            "cmd_status": cmd_status,
        }
    except Exception:
        return None


def _reset_locked() -> None:
    _ts.clear()
    for d in _accel: d.clear()
    for d in _mag: d.clear()
    for d in _gyro: d.clear()
    _roll.clear()
    _pitch.clear()
    _yaw.clear()
    _temp.clear()
    _quat_latest[:] = [1.0, 0.0, 0.0, 0.0]


def _resolve_cmd_status(cmd_status: tuple[str, int | None]) -> None:
    kind, seq = cmd_status
    if kind not in ("ok", "rejected"):
        return
    with _cmd_lock:
        for entry in _cmd_queue:
            if entry["seq"] == seq and entry["status"] == "pending":
                entry["status"] = kind
                break


def _send_frame(frame: bytes) -> bool:
    with _serial_lock:
        if _serial_handle is None:
            return False
        try:
            _serial_handle.write(frame)
            return True
        except Exception:
            return False


def _send_command(name: str, variant: int, payload: int | None) -> int | None:
    global _next_cmd_seq
    with _cmd_lock:
        seq = _next_cmd_seq
        _next_cmd_seq += 1

    frame = _cobs_encode(_encode_command_frame(seq, variant, payload)) + b"\x00"
    sent = _send_frame(frame)

    with _cmd_lock:
        _cmd_queue.appendleft({
            "seq": seq,
            "name": name,
            "status": "pending" if sent else "error",
            "ts": time.time(),
        })
    return seq if sent else None


def _serial_loop() -> None:
    global _state, _fault_flags, _seq_num, _serial_handle
    while True:
        try:
            with serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1) as ser:
                with _serial_lock:
                    _serial_handle = ser
                buf = bytearray()
                while True:
                    b = ser.read(1)
                    if not b:
                        continue
                    if b == b"\x00":
                        if buf:
                            try:
                                pkt = _parse(_cobs_decode(bytes(buf)))
                            except Exception:
                                pkt = None
                            if pkt:
                                w, x, y, z = pkt["quat"]
                                roll, pitch, yaw = _quat_to_euler(w, x, y, z)
                                ts = pkt["timestamp_us"] / 1_000_000
                                with _lock:
                                    if (
                                        pkt["seq_num"] == 0
                                        or pkt["state"] == 0
                                        or (_ts and ts <= _ts[-1])
                                    ):
                                        _reset_locked()
                                    _ts.append(ts)
                                    for i in range(3):
                                        _accel[i].append(pkt["accel"][i])
                                        _mag[i].append(pkt["mag"][i])
                                        _gyro[i].append(pkt["gyro"][i])
                                    _roll.append(roll)
                                    _pitch.append(pitch)
                                    _yaw.append(yaw)
                                    _quat_latest[:] = pkt["quat"]
                                    _temp.append(pkt["temp_c"])
                                    _state = pkt["state"]
                                    _fault_flags = pkt["fault_flags"]
                                    _seq_num = pkt["seq_num"]
                                _resolve_cmd_status(pkt["cmd_status"])
                        buf.clear()
                    else:
                        buf.extend(b)
        except serial.SerialException as e:
            print(f"serial error: {e}, retrying in 2s", file=sys.stderr)
            time.sleep(2)
        finally:
            with _serial_lock:
                _serial_handle = None


app = Dash(__name__, update_title=None)

app.title = "CUBERT Telemetry Dashboard"

_AXES = ["X", "Y", "Z"]
_COLORS = ["#e74c3c", "#2ecc71", "#3498db"]
_BG = "#0f0f0f"
_CARD_BG = "#1a1a1a"
_BORDER = "#2a2a2a"
_GRAPH_LAYOUT = dict(
    paper_bgcolor=_CARD_BG,
    plot_bgcolor=_CARD_BG,
    font={"color": "#cccccc", "family": "monospace"},
    xaxis={"gridcolor": _BORDER, "zerolinecolor": _BORDER, "title": "t since boot (s)"},
    yaxis={"gridcolor": _BORDER, "zerolinecolor": _BORDER},
    legend={"bgcolor": _CARD_BG, "bordercolor": _BORDER},
    margin={"l": 60, "r": 20, "t": 36, "b": 40},
)

_CARD_STYLE = {
    "display": "inline-block",
    "backgroundColor": _CARD_BG,
    "border": f"1px solid {_BORDER}",
    "borderRadius": "6px",
    "padding": "14px 24px",
    "marginRight": "12px",
    "marginBottom": "20px",
    "verticalAlign": "top",
}

_BTN_STYLE = {
    "backgroundColor": "#232323",
    "color": "#ccc",
    "border": f"1px solid {_BORDER}",
    "borderRadius": "4px",
    "padding": "8px 14px",
    "cursor": "pointer",
    "fontFamily": "monospace",
    "fontSize": "12px",
    "marginRight": "8px",
    "marginTop": "8px",
}

_CMD_STATUS_COLORS = {"pending": "#888", "ok": "#2ecc71", "rejected": "#e74c3c", "error": "#e74c3c"}
_CMD_STATUS_LABELS = {"pending": "PENDING", "ok": "OK", "rejected": "REJECTED", "error": "SEND ERR"}

app.layout = html.Div(
    style={"backgroundColor": _BG, "minHeight": "100vh", "padding": "24px", "fontFamily": "monospace"},
    children=[
        html.H2("CUBERT telemetry", style={"color": "#888", "fontWeight": "normal", "margin": "0 0 20px"}),
        dcc.Interval(id="tick", interval=100),
        html.Div(
            style={"display": "flex", "flexWrap": "wrap", "alignItems": "flex-start"},
            children=[
                html.Div(id="state-card", style=_CARD_STYLE),
                html.Div(id="fault-card", style=_CARD_STYLE),
                html.Div(id="temp-card", style=_CARD_STYLE),
                html.Div(id="seq-card", style=_CARD_STYLE),
            ],
        ),
        html.Div(
            style={"display": "flex", "flexWrap": "wrap", "alignItems": "flex-start"},
            children=[
                html.Div(
                    style={**_CARD_STYLE, "display": "block", "minWidth": "220px"},
                    children=[
                        html.Div("commands", style={"color": "#555", "fontSize": "11px", "marginBottom": "4px"}),
                        html.Button("Enter Safe Mode", id="btn-safe-mode", n_clicks=0, style=_BTN_STYLE),
                        html.Button("Recover Safe Mode", id="btn-recover-safe-mode", n_clicks=0, style=_BTN_STYLE),
                        html.Div(
                            style={"marginTop": "12px"},
                            children=[
                                dcc.Checklist(
                                    id="clear-faults-checklist",
                                    options=[{"label": f" {name}", "value": bit} for bit, name in _FAULT_DEFS],
                                    value=[],
                                    style={"fontSize": "12px"},
                                    labelStyle={"display": "block", "marginBottom": "2px"},
                                ),
                                html.Button(
                                    "Clear Selected Faults",
                                    id="btn-clear-faults",
                                    n_clicks=0,
                                    style=_BTN_STYLE,
                                ),
                            ],
                        ),
                    ],
                ),
                html.Div(
                    id="cmd-queue",
                    style={**_CARD_STYLE, "display": "block", "flex": "1", "minWidth": "320px", "maxHeight": "220px", "overflowY": "auto"},
                ),
            ],
        ),
        html.Div(id="cmd-send-dummy", style={"display": "none"}),
        html.Div(
            style={"display": "flex", "gap": "16px", "marginBottom": "16px"},
            children=[
                dcc.Graph(id="attitude-3d-graph", style={"flex": "0 0 420px", "height": "420px"}),
                dcc.Graph(id="attitude-graph", style={"flex": "1"}),
            ],
        ),
        dcc.Graph(id="accel-graph", style={"marginBottom": "16px"}),
        dcc.Graph(id="mag-graph", style={"marginBottom": "16px"}),
        dcc.Graph(id="gyro-graph"),
    ],
)


def _figure(ts: list, series: list[list], title: str, yaxis_title: str, labels: list[str] = _AXES) -> go.Figure:
    fig = go.Figure()
    for i, (s, label) in enumerate(zip(series, labels)):
        fig.add_trace(go.Scatter(x=ts, y=s, name=label, line={"color": _COLORS[i], "width": 1.5}, mode="lines"))
    fig.update_layout(title={"text": title, "font": {"size": 13}}, yaxis_title=yaxis_title, **_GRAPH_LAYOUT)
    return fig


def _attitude_3d_figure(w: float, x: float, y: float, z: float) -> go.Figure:
    x_ax = (1-2*(y*y+z*z), 2*(x*y+w*z),   2*(x*z-w*y))
    y_ax = (2*(x*y-w*z),   1-2*(x*x+z*z), 2*(y*z+w*x))
    z_ax = (2*(x*z+w*y),   2*(y*z-w*x),   1-2*(x*x+y*y))
    fig = go.Figure()
    for ax, color, label in zip([x_ax, y_ax, z_ax], _COLORS, _AXES):
        fig.add_trace(go.Scatter3d(
            x=[0, ax[0]], y=[0, ax[1]], z=[0, ax[2]],
            mode="lines+markers",
            line={"color": color, "width": 6},
            marker={"size": [0, 8], "color": color},
            name=label,
        ))
    axis_style = {"gridcolor": _BORDER, "zerolinecolor": _BORDER, "range": [-1.2, 1.2],
                  "backgroundcolor": _CARD_BG, "showticklabels": False}
    fig.update_layout(
        title={"text": "Attitude", "font": {"size": 13}},
        paper_bgcolor=_CARD_BG,
        font={"color": "#cccccc", "family": "monospace"},
        legend={"bgcolor": _CARD_BG, "bordercolor": _BORDER},
        margin={"l": 0, "r": 0, "t": 36, "b": 0},
        scene={"xaxis": {**axis_style, "title": "X"},
               "yaxis": {**axis_style, "title": "Y"},
               "zaxis": {**axis_style, "title": "Z"},
               "bgcolor": _CARD_BG,
               "aspectmode": "cube"},
    )
    return fig


@app.callback(
    Output("attitude-3d-graph", "figure"),
    Output("attitude-graph", "figure"),
    Output("accel-graph", "figure"),
    Output("mag-graph", "figure"),
    Output("gyro-graph", "figure"),
    Output("temp-card", "children"),
    Output("state-card", "children"),
    Output("fault-card", "children"),
    Output("seq-card", "children"),
    Output("cmd-queue", "children"),
    Input("tick", "n_intervals"),
)
def _update(_: int) -> tuple:
    with _lock:
        ts = list(_ts)
        accel = [list(d) for d in _accel]
        mag = [list(d) for d in _mag]
        gyro = [list(d) for d in _gyro]
        roll = list(_roll)
        pitch = list(_pitch)
        yaw = list(_yaw)
        quat = list(_quat_latest)
        temp = list(_temp)
        state = _state
        fault_flags = _fault_flags
        seq_num = _seq_num

    temp_str = f"{temp[-1]:.1f} °C" if temp else "—"
    state_name = _STATE_NAMES.get(state, f"?({state})")
    state_color = _STATE_COLORS.get(state, "#888")

    active_faults = [name for bit, name in _FAULT_DEFS if fault_flags & (1 << bit)]
    if active_faults:
        fault_children = [html.Div("faults", style={"color": "#555", "fontSize": "11px"})] + [
            html.Div(name, style={"color": "#e74c3c", "fontSize": "14px", "marginTop": "2px"})
            for name in active_faults
        ]
    else:
        fault_children = [
            html.Div("faults", style={"color": "#555", "fontSize": "11px"}),
            html.Div("none", style={"color": "#2ecc71", "fontSize": "14px"}),
        ]

    with _cmd_lock:
        queue_snapshot = list(_cmd_queue)

    queue_children = [html.Div("command queue", style={"color": "#555", "fontSize": "11px", "marginBottom": "8px"})]
    if not queue_snapshot:
        queue_children.append(html.Div("no commands sent", style={"color": "#555", "fontSize": "12px"}))
    else:
        for entry in queue_snapshot:
            color = _CMD_STATUS_COLORS.get(entry["status"], "#888")
            queue_children.append(
                html.Div(
                    style={
                        "display": "flex",
                        "justifyContent": "space-between",
                        "gap": "12px",
                        "padding": "4px 8px",
                        "borderBottom": f"1px solid {_BORDER}",
                        "fontSize": "12px",
                    },
                    children=[
                        html.Span(f"#{entry['seq']}", style={"color": "#666"}),
                        html.Span(entry["name"], style={"color": "#ccc", "flex": "1"}),
                        html.Span(
                            _CMD_STATUS_LABELS.get(entry["status"], entry["status"]),
                            style={"color": color, "fontWeight": "bold"},
                        ),
                    ],
                )
            )

    return (
        _attitude_3d_figure(*quat),
        _figure(ts, [roll, pitch, yaw], "Attitude (Euler)", "°", labels=["Roll", "Pitch", "Yaw"]),
        _figure(ts, accel, "Accelerometer", "m/s²"),
        _figure(ts, mag, "Magnetometer", "µT"),
        _figure(ts, gyro, "Gyroscope", "°/s"),
        [
            html.Div("temp", style={"color": "#555", "fontSize": "11px"}),
            html.Div(temp_str, style={"color": "#f0a500", "fontSize": "30px"}),
        ],
        [
            html.Div("state", style={"color": "#555", "fontSize": "11px"}),
            html.Div(state_name, style={"color": state_color, "fontSize": "30px"}),
        ],
        fault_children,
        [
            html.Div("seq", style={"color": "#555", "fontSize": "11px"}),
            html.Div(str(seq_num), style={"color": "#888", "fontSize": "30px"}),
        ],
        queue_children,
    )


@app.callback(
    Output("cmd-send-dummy", "children"),
    Input("btn-safe-mode", "n_clicks"),
    Input("btn-recover-safe-mode", "n_clicks"),
    Input("btn-clear-faults", "n_clicks"),
    State("clear-faults-checklist", "value"),
    prevent_initial_call=True,
)
def _on_command_click(
    _safe_clicks: int, _recover_clicks: int, _clear_clicks: int, selected_faults: list[int]
) -> str:
    if ctx.triggered_id == "btn-safe-mode":
        _send_command("EnterSafeMode", _CMD_VARIANTS["EnterSafeMode"], None)
    elif ctx.triggered_id == "btn-recover-safe-mode":
        _send_command("RecoverSafeMode", _CMD_VARIANTS["RecoverSafeMode"], None)
    elif ctx.triggered_id == "btn-clear-faults":
        bits = 0
        for bit in selected_faults or []:
            bits |= 1 << bit
        _send_command(f"ClearFaults(0x{bits:08x})", _CMD_VARIANTS["ClearFaults"], bits)
    return ""


if __name__ == "__main__":
    threading.Thread(target=_serial_loop, daemon=True).start()
    app.run(debug=True, use_reloader=False)
