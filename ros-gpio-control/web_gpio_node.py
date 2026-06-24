import rclpy
from rclpy.node import Node
from gpiozero import LED
from flask import Flask, render_template_string, redirect, url_for
import threading

# Flask Setup
app = Flask(__name__)
# Global variable to share the node instance with Flask routes
ros_node = None

# Simple HTML Template
HTML_PAGE = """
<!DOCTYPE html>
<html>
<head>
    <title>Pi GPIO Control</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
        body { font-family: sans-serif; text-align: center; padding-top: 50px; background: #f4f4f9; }
        .btn { 
            padding: 20px 40px; font-size: 24px; cursor: pointer; 
            color: white; border: none; border-radius: 10px; transition: 0.3s;
        }
        .on { background-color: #e74c3c; } /* Red for 'Turn Off' */
        .off { background-color: #2ecc71; } /* Green for 'Turn On' */
        .status { margin-bottom: 20px; font-size: 1.2em; }
    </style>
</head>
<body>
    <h1>GPIO 18 Controller</h1>
    <div class="status">Current State: <strong>{{ "HIGH" if state else "LOW" }}</strong></div>
    <form action="/toggle" method="post">
        <button type="submit" class="btn {{ 'on' if state else 'off' }}">
            {{ "Turn OFF" if state else "Turn ON" }}
        </button>
    </form>
</body>
</html>
"""

@app.route('/')
def index():
    return render_template_string(HTML_PAGE, state=ros_node.is_high)

@app.route('/toggle', methods=['POST'])
def toggle():
    ros_node.toggle_gpio()
    return redirect(url_for('index'))

class WebGpioNode(Node):
    def __init__(self):
        super().__init__('web_gpio_node')
        self.pin = LED(18)
        self.is_high = False
        self.get_logger().info("Web UI Node started. Waiting for inputs...")

    def toggle_gpio(self):
        if self.is_high:
            self.pin.off()
            self.get_logger().info("GPIO 18 -> LOW")
        else:
            self.pin.on()
            self.get_logger().info("GPIO 18 -> HIGH")
        self.is_high = not self.is_high

def run_flask():
    # Run Flask on port 5000, accessible to the whole network
    app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False)

def main(args=None):
    global ros_node
    rclpy.init(args=args)
    ros_node = WebGpioNode()

    # Start Flask in a separate thread so it doesn't block ROS 2
    flask_thread = threading.Thread(target=run_flask, daemon=True)
    flask_thread.start()

    try:
        rclpy.spin(ros_node)
    except KeyboardInterrupt:
        pass
    finally:
        ros_node.pin.off()
        ros_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
