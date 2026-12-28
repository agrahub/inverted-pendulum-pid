"""Visualization builders: HTML5 canvas cart-pole animation and Plotly charts."""

from __future__ import annotations

import json
import math
from collections.abc import Sequence

import plotly.graph_objects as go

from inverted_pendulum_pid.simulator import SimulationFrame


def build_angle_chart(frames: Sequence[SimulationFrame]) -> go.Figure:
    """Build an interactive Plotly chart of pole angle (rad) vs. setpoint."""
    times = [f.time for f in frames]
    thetas = [f.theta for f in frames]
    setpoints = [f.setpoint for f in frames]

    fig = go.Figure()
    fig.add_trace(
        go.Scatter(
            x=times,
            y=thetas,
            mode="lines",
            name="Pole Angle (theta)",
            line={"color": "#1f77b4", "width": 2.2},
        )
    )
    fig.add_trace(
        go.Scatter(
            x=times,
            y=setpoints,
            mode="lines",
            name="Setpoint",
            line={"color": "#d62728", "width": 1.6, "dash": "dash"},
        )
    )
    fig.update_layout(
        title="Pole Angle vs. Setpoint",
        xaxis_title="Time (s)",
        yaxis_title="Angle (rad)",
        height=300,
        margin={"l": 48, "r": 20, "t": 44, "b": 40},
        legend={"orientation": "h", "y": 1.15},
    )
    return fig


def build_pid_terms_chart(frames: Sequence[SimulationFrame]) -> go.Figure:
    """Build a Plotly chart showing P, I, D terms and total applied force."""
    times = [f.time for f in frames]
    p_terms = [f.p_term for f in frames]
    i_terms = [f.i_term for f in frames]
    d_terms = [f.d_term for f in frames]
    forces = [f.force for f in frames]

    fig = go.Figure()
    fig.add_trace(
        go.Scatter(
            x=times,
            y=p_terms,
            mode="lines",
            name="P Term",
            line={"color": "#1f77b4", "width": 1.6},
        )
    )
    fig.add_trace(
        go.Scatter(
            x=times,
            y=i_terms,
            mode="lines",
            name="I Term",
            line={"color": "#2ca02c", "width": 1.6},
        )
    )
    fig.add_trace(
        go.Scatter(
            x=times,
            y=d_terms,
            mode="lines",
            name="D Term",
            line={"color": "#ff7f0e", "width": 1.6},
        )
    )
    fig.add_trace(
        go.Scatter(
            x=times,
            y=forces,
            mode="lines",
            name="Total Force (N)",
            line={"color": "#111827", "width": 2.0, "dash": "dot"},
        )
    )
    fig.update_layout(
        title="PID Control Effort Breakdown",
        xaxis_title="Time (s)",
        yaxis_title="Force (N)",
        height=300,
        margin={"l": 48, "r": 20, "t": 44, "b": 40},
        legend={"orientation": "h", "y": 1.15},
    )
    return fig


def build_cart_pole_canvas_html(
    frames: Sequence[SimulationFrame],
    pole_half_length: float,
    *,
    autoplay: bool = True,
    show_controls: bool = True,
    canvas_height: int = 300,
) -> str:
    """Return an inline HTML5 canvas animation with camera-following track.

    Draws the pole at its full physical length ``2 * pole_half_length`` so
    visuals match the Lagrangian half-length ``L`` convention.
    """
    full_length = 2.0 * pole_half_length
    payload = [
        {
            "t": round(f.time, 4),
            "x": round(f.x, 5),
            "theta": round(f.theta, 5),
            "force": round(f.force, 3),
            "dist": round(f.disturbance, 3),
        }
        for f in frames
    ]
    data_json = json.dumps(payload)
    autoplay_js = "true" if autoplay else "false"
    controls_display = "flex" if show_controls else "none"
    max_idx = max(0, len(payload) - 1)

    return f"""<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8" />
<style>
  body {{
    margin: 0;
    padding: 0;
    font-family: system-ui, -apple-system, sans-serif;
    background: transparent;
    color: #1f2937;
  }}
  canvas {{
    width: 100%;
    height: {canvas_height}px;
    border: 1px solid #d1d5db;
    border-radius: 8px;
    background: #f9fafb;
    display: block;
  }}
  .controls {{
    display: {controls_display};
    align-items: center;
    gap: 10px;
    margin-top: 8px;
    font-size: 13px;
  }}
  button {{
    padding: 4px 12px;
    border: 1px solid #cbd5e1;
    border-radius: 6px;
    background: #ffffff;
    cursor: pointer;
    font-weight: 600;
  }}
  input[type="range"] {{
    flex: 1;
  }}
  .meta {{
    font-variant-numeric: tabular-nums;
    min-width: 195px;
    text-align: right;
  }}
</style>
</head>
<body>
<canvas id="simCanvas"></canvas>
<div class="controls">
  <button id="playBtn">Pause</button>
  <input id="scrubber" type="range" min="0" max="{max_idx}" value="0" />
  <span class="meta" id="readout">t=0.00s | x=0.00m | θ=0.0°</span>
</div>
<script>
const frames = {data_json};
const fullLength = {full_length:.6f};
const canvas = document.getElementById("simCanvas");
const ctx = canvas.getContext("2d");
const playBtn = document.getElementById("playBtn");
const scrubber = document.getElementById("scrubber");
const readout = document.getElementById("readout");

let idx = 0;
let playing = {autoplay_js};
let lastTick = performance.now();

function resizeCanvas() {{
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.max(1, Math.floor(rect.width * dpr));
  canvas.height = Math.max(1, Math.floor(rect.height * dpr));
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}}

function drawArrow(x1, y1, x2, y2, color) {{
  const head = 7;
  const angle = Math.atan2(y2 - y1, x2 - x1);
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x2, y2);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(x2, y2);
  ctx.lineTo(
    x2 - head * Math.cos(angle - Math.PI / 6),
    y2 - head * Math.sin(angle - Math.PI / 6)
  );
  ctx.lineTo(
    x2 - head * Math.cos(angle + Math.PI / 6),
    y2 - head * Math.sin(angle + Math.PI / 6)
  );
  ctx.closePath();
  ctx.fill();
}}

function render(frame) {{
  const w = canvas.getBoundingClientRect().width;
  const h = canvas.getBoundingClientRect().height;
  ctx.clearRect(0, 0, w, h);

  const ppm = Math.min(115, Math.max(60, h * 0.36));
  const trackY = h * 0.50;
  const centerX = w * 0.5;
  const camX = frame.x;

  // Scrolling world grid (shows single-loop cart drift)
  ctx.strokeStyle = "#e5e7eb";
  ctx.fillStyle = "#6b7280";
  ctx.font = "11px system-ui, sans-serif";
  ctx.lineWidth = 1;
  const halfMeters = w / (2 * ppm) + 1;
  const startM = Math.floor(camX - halfMeters);
  const endM = Math.ceil(camX + halfMeters);
  for (let m = startM; m <= endM; m += 1) {{
    const sx = centerX + (m - camX) * ppm;
    ctx.beginPath();
    ctx.moveTo(sx, 0);
    ctx.lineTo(sx, trackY + 26);
    ctx.stroke();
    ctx.fillText(m + "m", sx + 4, trackY + 22);
  }}

  // Track rail
  ctx.strokeStyle = "#374151";
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(0, trackY);
  ctx.lineTo(w, trackY);
  ctx.stroke();

  // Cart
  const cartW = 0.55 * ppm;
  const cartH = 0.28 * ppm;
  const cartX = centerX - cartW / 2;
  const cartY = trackY - cartH;
  ctx.fillStyle = "#1e3a8a";
  ctx.fillRect(cartX, cartY, cartW, cartH);

  // Pole (full length = 2 * L)
  const pivotX = centerX;
  const pivotY = cartY;
  const tipX = pivotX + fullLength * ppm * Math.sin(frame.theta);
  const tipY = pivotY - fullLength * ppm * Math.cos(frame.theta);
  ctx.strokeStyle = "#dc2626";
  ctx.lineWidth = 6;
  ctx.lineCap = "round";
  ctx.beginPath();
  ctx.moveTo(pivotX, pivotY);
  ctx.lineTo(tipX, tipY);
  ctx.stroke();

  // Pivot joint
  ctx.fillStyle = "#f9fafb";
  ctx.strokeStyle = "#111827";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(pivotX, pivotY, 5, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();

  // Control force arrow
  if (Math.abs(frame.force) > 0.2) {{
    const len = Math.max(-90, Math.min(90, frame.force * 2.2));
    const yMid = cartY + cartH / 2;
    drawArrow(pivotX, yMid, pivotX + len, yMid, "#059669");
  }}

  // Disturbance indicator
  if (Math.abs(frame.dist) > 0.01) {{
    ctx.fillStyle = "#b91c1c";
    ctx.font = "bold 13px system-ui, sans-serif";
    ctx.fillText("IMPULSE: " + frame.dist.toFixed(1) + " N", 14, 24);
  }}

  const deg = (frame.theta * 180) / Math.PI;
  readout.textContent =
    "t=" + frame.t.toFixed(2) + "s | " +
    "x=" + frame.x.toFixed(2) + "m | " +
    "θ=" + deg.toFixed(1) + "°";
}}

function tick(now) {{
  if (playing && frames.length > 1) {{
    const dtFrame = frames[1].t - frames[0].t || 0.01;
    const elapsed = (now - lastTick) / 1000;
    const step = Math.floor(elapsed / dtFrame);
    if (step >= 1) {{
      idx = (idx + step) % frames.length;
      scrubber.value = String(idx);
      lastTick = now;
    }}
  }} else {{
    lastTick = now;
  }}
  if (frames.length > 0) {{
    render(frames[idx]);
  }}
  requestAnimationFrame(tick);
}}

playBtn.addEventListener("click", () => {{
  playing = !playing;
  playBtn.textContent = playing ? "Pause" : "Play";
}});

scrubber.addEventListener("input", () => {{
  idx = Number(scrubber.value);
  if (frames.length > 0) {{
    render(frames[idx]);
  }}
}});

window.addEventListener("resize", () => {{
  resizeCanvas();
  if (frames.length > 0) {{
    render(frames[idx]);
  }}
}});

resizeCanvas();
if (frames.length > 0) {{
  render(frames[0]);
}}
playBtn.textContent = playing ? "Pause" : "Play";
requestAnimationFrame(tick);
</script>
</body>
</html>
"""


def format_angle_degrees(theta_rad: float) -> float:
    """Convert radians to degrees for UI metric display."""
    return math.degrees(theta_rad)
