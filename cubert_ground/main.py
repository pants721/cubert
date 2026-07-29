import collections
import struct
import sys
import threading
import time

import serial
from dash import Dash, Input, Output, dcc, html
import plotly.graph_objects as go

SERIAL_PORT = "/dev/ttyACM0"
BAUD_RATE = 115_200
HISTORY = 200

_lock = threading.Lock()
_ts: collections.deque[float] = collections.deque(maxlen=HISTORY)
_accel: list[collections.deque[float]] = [collections.deque(maxlen=HISTORY) for _ in range(3)]
_mag: list[collections.deque[float]] = [collections.deque(maxlen=HISTORY) for _ in range(3)]
_gyro: list[collections.deque[float]] = [collections.deque(maxlen=HISTORY) for _ in range(3)]
_temp: collections.deque[float] = collections.deque(maxlen=HISTORY)
_state: int = 0
_fault_flags: int = 0
_seq_num: int = 0

# From states.csv
_STATE_NAMES = {0: "Boot", 1: "Nominal", 2: "SafeMode"}
_STATE_COLORS = {0: "#f0a500", 1: "#2ecc71", 2: "#e74c3c"}

# From fault_flags.csv
_FAULT_DEFS = [
    (0, "OVERHEAT"),
    (1, "UNDERTEMP"),
    (2, "SENSOR_DROPOUT"),
    (3, "HW_INIT_FAIL"),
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


# BNO055 output scales (unit_sel defaults: m/s², µT, dps)
_ACCEL_SCALE = 1 / 100   # LSB → m/s²
_MAG_SCALE   = 1 / 16    # LSB → µT
_GYRO_SCALE  = 1 / 16    # LSB → °/s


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
        (temp_c,) = struct.unpack_from("<f", raw, pos)
        return {
            "seq_num": seq_num,
            "timestamp_us": timestamp_us,
            "state": state,
            "fault_flags": fault_flags,
            "accel": accel,
            "mag": mag,
            "gyro": gyro,
            "temp_c": temp_c,
        }
    except Exception:
        return None


def _serial_loop() -> None:
    global _state, _fault_flags, _seq_num
    while True:
        try:
            with serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1) as ser:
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
                                with _lock:
                                    _ts.append(pkt["timestamp_us"] / 1_000_000)
                                    for i in range(3):
                                        _accel[i].append(pkt["accel"][i])
                                        _mag[i].append(pkt["mag"][i])
                                        _gyro[i].append(pkt["gyro"][i])
                                    _temp.append(pkt["temp_c"])
                                    _state = pkt["state"]
                                    _fault_flags = pkt["fault_flags"]
                                    _seq_num = pkt["seq_num"]
                        buf.clear()
                    else:
                        buf.extend(b)
        except serial.SerialException as e:
            print(f"serial error: {e}, retrying in 2s", file=sys.stderr)
            time.sleep(2)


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
        dcc.Graph(id="accel-graph", style={"marginBottom": "16px"}),
        dcc.Graph(id="mag-graph", style={"marginBottom": "16px"}),
        dcc.Graph(id="gyro-graph"),
    ],
)


def _figure(ts: list, series: list[list], title: str, yaxis_title: str) -> go.Figure:
    fig = go.Figure()
    for i, (s, ax) in enumerate(zip(series, _AXES)):
        fig.add_trace(go.Scatter(x=ts, y=s, name=ax, line={"color": _COLORS[i], "width": 1.5}, mode="lines"))
    fig.update_layout(title={"text": title, "font": {"size": 13}}, yaxis_title=yaxis_title, **_GRAPH_LAYOUT)
    return fig


@app.callback(
    Output("accel-graph", "figure"),
    Output("mag-graph", "figure"),
    Output("gyro-graph", "figure"),
    Output("temp-card", "children"),
    Output("state-card", "children"),
    Output("fault-card", "children"),
    Output("seq-card", "children"),
    Input("tick", "n_intervals"),
)
def _update(_: int) -> tuple:
    with _lock:
        ts = list(_ts)
        accel = [list(d) for d in _accel]
        mag = [list(d) for d in _mag]
        gyro = [list(d) for d in _gyro]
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

    return (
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
    )


if __name__ == "__main__":
    threading.Thread(target=_serial_loop, daemon=True).start()
    app.run(debug=True, use_reloader=False)
