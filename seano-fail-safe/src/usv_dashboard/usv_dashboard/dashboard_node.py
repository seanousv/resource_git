#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from flask import Flask, jsonify, render_template
import threading
import os
import json

status_data = {}
status_lock = threading.Lock()

app = Flask(
    __name__,
    template_folder=os.path.join(os.path.dirname(__file__), 'templates')
)

@app.route('/')
def index():
    return render_template('index.html')

@app.route('/status')
def get_status():
    with status_lock:
        return jsonify(status_data)

def run_flask():
    app.run(host='0.0.0.0', port=5000, debug=False)

class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')
        self.create_subscription(String, '/usv/status', self.callback, 10)

    def callback(self, msg):
        global status_data
        try:
            with status_lock:
                status_data = json.loads(msg.data)
        except Exception as e:
            self.get_logger().error(f"Parse error: {e}")

def main():
    rclpy.init()
    node = DashboardNode()

    thread = threading.Thread(target=run_flask)
    thread.daemon = True
    thread.start()

    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()