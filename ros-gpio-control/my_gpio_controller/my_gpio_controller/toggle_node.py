import rclpy
from rclpy.node import Node
from gpiozero import LED  # We use LED class as a simple way to control any GPIO output
from time import sleep

class GpioToggleNode(Node):
    def __init__(self):
        super().__init__('gpio_toggle_node')
        
        # Initialize GPIO 18
        # Using gpiozero, '18' refers to the BCM pin numbering
        self.pin = LED(18)
        
        # Internal state tracker
        self.is_high = False
        
        # Create a timer that calls the callback every 2.0 seconds
        self.timer_period = 2.0  # seconds
        self.timer = self.create_timer(self.timer_period, self.timer_callback)
        
        self.get_logger().info('GPIO 18 Toggle Node has started. Alternating every 2 seconds...')

    def timer_callback(self):
        if self.is_high:
            self.pin.off()
            self.get_logger().info('Setting GPIO 18 to LOW')
        else:
            self.pin.on()
            self.get_logger().info('Setting GPIO 18 to HIGH')
        
        # Flip the state
        self.is_high = not self.is_high

def main(args=None):
    rclpy.init(args=args)
    node = GpioToggleNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down node...')
    finally:
        # Cleanup: Ensure the pin is off when we stop
        node.pin.off()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
