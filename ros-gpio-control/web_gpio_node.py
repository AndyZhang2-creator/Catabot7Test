import threading

import rclpy
from flask import Flask, jsonify, redirect, render_template_string, url_for
from gpiozero import LED
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger


app = Flask(__name__)
ros_node = None


HTML_PAGE = """
<!DOCTYPE html>
<html>
<head>
    <title>Electromagnet Control</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
        body { font-family: sans-serif; text-align: center; padding-top: 50px; background: #f4f4f9; }
        form { display: inline-block; margin: 8px; }
        .btn {
            padding: 20px 40px; font-size: 24px; cursor: pointer;
            color: white; border: none; border-radius: 10px; transition: 0.3s;
        }
        .on { background-color: #e74c3c; }
        .off { background-color: #2ecc71; }
        .toggle { background-color: #34495e; }
        .status { margin-bottom: 20px; font-size: 1.2em; }
        .meta { color: #555; margin-top: 24px; }
    </style>
</head>
<body>
    <h1>Electromagnet</h1>
    <div class="status">Current State: <strong>{{ "ENERGIZED" if state else "RELEASED" }}</strong></div>
    <form action="/on" method="post">
        <button type="submit" class="btn on">Energize</button>
    </form>
    <form action="/off" method="post">
        <button type="submit" class="btn off">Release</button>
    </form>
    <form action="/toggle" method="post">
        <button type="submit" class="btn toggle">Toggle</button>
    </form>
    <div class="meta">GPIO {{ gpio_pin }} | ROS topic /electromagnet/command</div>
</body>
</html>
"""


class ElectromagnetController:
    def __init__(self, pin, logger, initial_state=False):
        self._pin = pin
        self._logger = logger
        self._lock = threading.Lock()
        self._is_on = None
        self.set_state(initial_state, source='startup')

    @property
    def is_on(self):
        with self._lock:
            return self._is_on

    def _drive_pin_unlocked(self, enabled):
        if enabled:
            self._pin.on()
        else:
            self._pin.off()
        self._is_on = enabled

    def set_state(self, enabled, source='unknown'):
        enabled = bool(enabled)
        with self._lock:
            self._drive_pin_unlocked(enabled)

        state_name = 'ENERGIZED' if enabled else 'RELEASED'
        self._logger.info(f'Electromagnet -> {state_name} ({source})')
        return enabled

    def toggle(self, source='unknown'):
        with self._lock:
            next_state = not self._is_on
            self._drive_pin_unlocked(next_state)

        state_name = 'ENERGIZED' if next_state else 'RELEASED'
        self._logger.info(f'Electromagnet -> {state_name} ({source})')
        return next_state

    def off(self, source='shutdown'):
        return self.set_state(False, source=source)


def _get_node_or_503():
    if ros_node is None:
        return None, (jsonify({'error': 'ROS node is not ready'}), 503)
    return ros_node, None


@app.route('/')
def index():
    node, error = _get_node_or_503()
    if error:
        return error
    return render_template_string(HTML_PAGE, state=node.is_on, gpio_pin=node.gpio_pin)


@app.route('/on', methods=['POST'])
def turn_on():
    node, error = _get_node_or_503()
    if error:
        return error
    node.set_magnet(True, source='web /on')
    return redirect(url_for('index'))


@app.route('/off', methods=['POST'])
def turn_off():
    node, error = _get_node_or_503()
    if error:
        return error
    node.set_magnet(False, source='web /off')
    return redirect(url_for('index'))


@app.route('/toggle', methods=['POST'])
def toggle():
    node, error = _get_node_or_503()
    if error:
        return error
    node.toggle_magnet(source='web /toggle')
    return redirect(url_for('index'))


@app.route('/state')
def state():
    node, error = _get_node_or_503()
    if error:
        return error
    return jsonify({'energized': node.is_on, 'gpio_pin': node.gpio_pin})


class WebGpioNode(Node):
    def __init__(self):
        super().__init__('web_gpio_node')

        self.declare_parameter('gpio_pin', 18)
        # The relay board energizes the magnet when its input is pulled LOW,
        # so the driver is active-low: released = GPIO high, energized = GPIO low.
        self.declare_parameter('active_high', False)
        self.declare_parameter('initial_state', False)
        self.declare_parameter('web_host', '0.0.0.0')
        self.declare_parameter('web_port', 5000)

        self.gpio_pin = int(self.get_parameter('gpio_pin').value)
        active_high = bool(self.get_parameter('active_high').value)
        initial_state = bool(self.get_parameter('initial_state').value)
        self.web_host = str(self.get_parameter('web_host').value)
        self.web_port = int(self.get_parameter('web_port').value)

        self.pin = LED(self.gpio_pin, active_high=active_high)
        self.controller = ElectromagnetController(
            self.pin,
            self.get_logger(),
            initial_state=initial_state,
        )

        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_publisher = self.create_publisher(Bool, '/electromagnet/state', state_qos)
        self.command_subscription = self.create_subscription(
            Bool,
            '/electromagnet/command',
            self.command_callback,
            10,
        )
        self.set_service = self.create_service(SetBool, '/electromagnet/set', self.set_callback)
        self.toggle_service = self.create_service(Trigger, '/electromagnet/toggle', self.toggle_callback)
        self.publish_state()

        self.get_logger().info(
            'Electromagnet node ready: '
            '/electromagnet/command (std_msgs/Bool), '
            '/electromagnet/state (std_msgs/Bool), '
            '/electromagnet/set (std_srvs/SetBool), '
            '/electromagnet/toggle (std_srvs/Trigger)'
        )

    @property
    def is_on(self):
        return self.controller.is_on

    def publish_state(self):
        msg = Bool()
        msg.data = self.is_on
        self.state_publisher.publish(msg)

    def set_magnet(self, enabled, source='unknown'):
        state = self.controller.set_state(enabled, source=source)
        self.publish_state()
        return state

    def toggle_magnet(self, source='unknown'):
        state = self.controller.toggle(source=source)
        self.publish_state()
        return state

    def command_callback(self, msg):
        self.set_magnet(msg.data, source='topic /electromagnet/command')

    def set_callback(self, request, response):
        state = self.set_magnet(request.data, source='service /electromagnet/set')
        response.success = True
        response.message = 'electromagnet energized' if state else 'electromagnet released'
        return response

    def toggle_callback(self, request, response):
        del request
        state = self.toggle_magnet(source='service /electromagnet/toggle')
        response.success = True
        response.message = 'electromagnet energized' if state else 'electromagnet released'
        return response


def run_flask(host, port):
    app.run(host=host, port=port, debug=False, use_reloader=False)


def main(args=None):
    global ros_node
    rclpy.init(args=args)
    ros_node = WebGpioNode()

    flask_thread = threading.Thread(
        target=run_flask,
        args=(ros_node.web_host, ros_node.web_port),
        daemon=True,
    )
    flask_thread.start()

    try:
        rclpy.spin(ros_node)
    except KeyboardInterrupt:
        pass
    finally:
        ros_node.controller.off()
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
