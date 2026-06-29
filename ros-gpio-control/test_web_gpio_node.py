import unittest

import web_gpio_node
from web_gpio_node import ElectromagnetController


class FakePin:
    def __init__(self):
        self.calls = []

    def on(self):
        self.calls.append('on')

    def off(self):
        self.calls.append('off')


class FakeLogger:
    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(message)


class ElectromagnetControllerTest(unittest.TestCase):
    def test_initializes_released_by_default(self):
        pin = FakePin()
        controller = ElectromagnetController(pin, FakeLogger())

        self.assertFalse(controller.is_on)
        self.assertEqual(pin.calls, ['off'])

    def test_set_state_drives_pin(self):
        pin = FakePin()
        controller = ElectromagnetController(pin, FakeLogger())

        self.assertTrue(controller.set_state(True, source='test'))
        self.assertTrue(controller.is_on)
        self.assertEqual(pin.calls[-1], 'on')

        self.assertFalse(controller.set_state(False, source='test'))
        self.assertFalse(controller.is_on)
        self.assertEqual(pin.calls[-1], 'off')

    def test_toggle_flips_current_state(self):
        pin = FakePin()
        controller = ElectromagnetController(pin, FakeLogger())

        self.assertTrue(controller.toggle(source='test'))
        self.assertEqual(pin.calls[-1], 'on')

        self.assertFalse(controller.toggle(source='test'))
        self.assertEqual(pin.calls[-1], 'off')


class FakeNode:
    def __init__(self):
        self.gpio_pin = 18
        self.is_on = False
        self.actions = []

    def set_magnet(self, enabled, source='unknown'):
        self.is_on = bool(enabled)
        self.actions.append(('set', self.is_on, source))
        return self.is_on

    def toggle_magnet(self, source='unknown'):
        self.is_on = not self.is_on
        self.actions.append(('toggle', self.is_on, source))
        return self.is_on


class FlaskRoutesTest(unittest.TestCase):
    def setUp(self):
        self.previous_node = web_gpio_node.ros_node
        self.node = FakeNode()
        web_gpio_node.ros_node = self.node
        self.client = web_gpio_node.app.test_client()

    def tearDown(self):
        web_gpio_node.ros_node = self.previous_node

    def test_state_endpoint_reports_current_state(self):
        response = self.client.get('/state')

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.get_json(), {'energized': False, 'gpio_pin': 18})

    def test_web_routes_drive_node(self):
        self.assertEqual(self.client.post('/on').status_code, 302)
        self.assertEqual(self.node.actions[-1], ('set', True, 'web /on'))

        self.assertEqual(self.client.post('/off').status_code, 302)
        self.assertEqual(self.node.actions[-1], ('set', False, 'web /off'))

        self.assertEqual(self.client.post('/toggle').status_code, 302)
        self.assertEqual(self.node.actions[-1], ('toggle', True, 'web /toggle'))


if __name__ == '__main__':
    unittest.main()
