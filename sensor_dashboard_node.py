#!/usr/bin/env python3
"""
sensor_dashboard_node.py
Live dashboard for the water-quality probes. Subscribes to the RTD and DO
topics and shows the latest readings two ways:

  - Web page:  http://<pi-ip>:5001   (auto-refreshes every second; JSON at /data)
  - Terminal:  one summary line every 5 s in this node's tmux window

Subscribed topics:
    /atlas/rtd/temperature       sensor_msgs/Temperature   (Celsius)
    /atlas/do/dissolved_oxygen   std_msgs/Float64          (mg/L)
    /atlas/do/saturation         std_msgs/Float64          (% air saturation,
                                 only published if the EZO-DO has O,%,1 set)

A reading older than stale_after_s (default 5 s) is greyed out on the page and
flagged in the terminal, so a dead probe node is obvious at a glance.

Parameters:
    web_host       default 0.0.0.0
    web_port       default 5001  (5000 is the electromagnet web UI)
    stale_after_s  default 5.0
"""

import logging
import threading
import time

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64
from sensor_msgs.msg import Temperature

from flask import Flask, Response, jsonify

PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Catabot Sensors</title>
<style>
  body { margin: 0; font-family: system-ui, sans-serif; background: #10151c;
         color: #e8edf4; }
  header { padding: 14px 20px; border-bottom: 1px solid #232c38;
           display: flex; justify-content: space-between; align-items: baseline; }
  h1 { font-size: 1.1rem; margin: 0; font-weight: 600; }
  #status { font-size: 0.8rem; color: #8b97a6; }
  #status.offline { color: #ff6b6b; }
  main { display: flex; flex-wrap: wrap; gap: 16px; padding: 20px;
         justify-content: center; }
  .card { background: #1a2230; border: 1px solid #232c38; border-radius: 12px;
          padding: 18px 26px; min-width: 220px; text-align: center; }
  .card .label { font-size: 0.85rem; color: #8b97a6; margin-bottom: 6px; }
  .card .value { font-size: 3.2rem; font-weight: 700; font-variant-numeric:
                 tabular-nums; line-height: 1.1; }
  .card .unit { font-size: 1.1rem; color: #8b97a6; margin-left: 4px; }
  .card .age { font-size: 0.75rem; color: #8b97a6; margin-top: 8px; }
  .card.stale .value { color: #566170; }
  .card.stale .age { color: #ff6b6b; }
</style>
</head>
<body>
<header>
  <h1>Catabot water sensors</h1>
  <span id="status">connecting&hellip;</span>
</header>
<main id="cards"></main>
<script>
const cards = {};
function card(key, label, unit) {
  const el = document.createElement('div');
  el.className = 'card';
  el.innerHTML = '<div class="label">' + label + '</div>' +
                 '<div><span class="value">&mdash;</span>' +
                 '<span class="unit">' + unit + '</span></div>' +
                 '<div class="age">waiting for data</div>';
  document.getElementById('cards').appendChild(el);
  cards[key] = el;
  return el;
}
async function tick() {
  const status = document.getElementById('status');
  let d;
  try {
    d = await (await fetch('/data')).json();
    status.textContent = 'updated ' + new Date().toLocaleTimeString();
    status.className = '';
  } catch (e) {
    status.textContent = 'dashboard unreachable';
    status.className = 'offline';
    return;
  }
  for (const [key, m] of Object.entries(d.metrics)) {
    const el = cards[key] || card(key, m.label, m.unit);
    const value = el.querySelector('.value');
    const age = el.querySelector('.age');
    if (m.value === null) {
      value.textContent = '—';
      age.textContent = 'waiting for data';
      el.classList.add('stale');
    } else if (m.age > d.stale_after) {
      value.textContent = m.value.toFixed(2);
      age.textContent = 'STALE — last update ' + Math.round(m.age) + 's ago';
      el.classList.add('stale');
    } else {
      value.textContent = m.value.toFixed(2);
      age.textContent = 'live';
      el.classList.remove('stale');
    }
  }
}
setInterval(tick, 1000);
tick();
</script>
</body>
</html>
"""


class SensorDashboard(Node):
    def __init__(self):
        super().__init__('sensor_dashboard')

        self.declare_parameter('web_host', '0.0.0.0')
        self.declare_parameter('web_port', 5001)
        self.declare_parameter('stale_after_s', 5.0)

        host = self.get_parameter('web_host').value
        port = int(self.get_parameter('web_port').value)
        self.stale_after = float(self.get_parameter('stale_after_s').value)

        # Latest reading per metric; stamp is wall time of arrival.
        self.metrics = {
            'temperature': {'label': 'Water temperature', 'unit': '°C',
                            'value': None, 'stamp': None},
            'do_mgl':      {'label': 'Dissolved oxygen', 'unit': 'mg/L',
                            'value': None, 'stamp': None},
            'do_sat':      {'label': 'DO saturation', 'unit': '%',
                            'value': None, 'stamp': None},
        }

        self.create_subscription(Temperature, '/atlas/rtd/temperature',
                                 lambda m: self._store('temperature', m.temperature), 10)
        self.create_subscription(Float64, '/atlas/do/dissolved_oxygen',
                                 lambda m: self._store('do_mgl', m.data), 10)
        self.create_subscription(Float64, '/atlas/do/saturation',
                                 lambda m: self._store('do_sat', m.data), 10)

        self.create_timer(5.0, self._log_summary)

        threading.Thread(target=self._serve, args=(host, port), daemon=True).start()
        self.get_logger().info(
            f'Dashboard on http://{host}:{port}  (JSON at /data, '
            f'stale after {self.stale_after:.0f}s)')

    def _store(self, key, value):
        m = self.metrics[key]
        m['value'] = float(value)
        m['stamp'] = time.time()

    def _log_summary(self):
        now = time.time()
        parts = []
        for m in self.metrics.values():
            if m['stamp'] is None:
                continue
            age = now - m['stamp']
            flag = '' if age <= self.stale_after else f' STALE {age:.0f}s'
            parts.append(f"{m['label']} {m['value']:.2f} {m['unit']}{flag}")
        self.get_logger().info(' | '.join(parts) if parts else 'no sensor data yet')

    def _serve(self, host, port):
        logging.getLogger('werkzeug').setLevel(logging.WARNING)
        app = Flask(__name__)

        @app.route('/')
        def index():
            return Response(PAGE, mimetype='text/html')

        @app.route('/data')
        def data():
            now = time.time()
            out = {}
            for key, m in self.metrics.items():
                out[key] = {
                    'label': m['label'],
                    'unit': m['unit'],
                    'value': m['value'],
                    'age': None if m['stamp'] is None else round(now - m['stamp'], 1),
                }
            return jsonify({'stale_after': self.stale_after, 'metrics': out})

        app.run(host=host, port=port, debug=False, use_reloader=False)


def main(args=None):
    rclpy.init(args=args)
    node = SensorDashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
