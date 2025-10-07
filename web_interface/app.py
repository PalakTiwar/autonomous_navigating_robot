import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from flask import Flask, render_template, request
import threading
import time
import sys
import subprocess
import os # Import os for path handling

# --- Configuration ---
ROOM_NAVIGATION_NODE_PATH = os.path.expanduser('~/ros2_ws/src/my_robot_package/room_navigation_node.py')
# NOTE: Adjust the path above to where your room_navigation_node.py is located.

# --- ROS 2 Node setup ---
class RoomPublisherNode(Node):
    def __init__(self):
        super().__init__('room_cleaning_publisher')
        self.publisher_ = self.create_publisher(String, '/room_to_clean', 10)
        self.get_logger().info('ROS 2 Room Cleaning Publisher Node initialized.')

    def publish_room_command(self, room_name):
        msg = String()
        msg.data = room_name
        self.publisher_.publish(msg)
        self.get_logger().info(f'ROS 2 Published: "{room_name}" to /room_to_clean')

# Global variable for the ROS 2 node instance and subprocess
ros_node_instance = None
navigation_node_process = None

# Function to run the ROS 2 spin in a separate thread
def ros_spin_thread():
    global ros_node_instance
    rclpy.init(args=None)
    ros_node_instance = RoomPublisherNode()
    rclpy.spin(ros_node_instance)
    ros_node_instance.destroy_node()
    # rclpy.shutdown() # This is handled in the main thread cleanup
    print("ROS 2 thread shut down.")


# --- Flask App setup ---
app = Flask(__name__)

# Route for the main UI page (home.html)
@app.route('/')
def home_page():
    return render_template('home.html')

# Route for handling cleaning commands
@app.route('/start-cleaning')
def start_cleaning():
    room = request.args.get('room')
    if room:
        if ros_node_instance:
            ros_node_instance.publish_room_command(room)
            print(f"Published: {room}")
            return render_template('status.html', room=room)
        else:
            print("Error: ROS 2 node not initialized.")
            return "ROS 2 node not ready. Please try again."
    return "No room specified."

# Route for the status page
@app.route('/status_page')
def status_page():
    return render_template('status.html', room="Unknown Room")

# --- Main App Execution ---
if __name__ == '__main__':
    # 1. Start the ROS 2 spin in a separate daemon thread
    ros_thread = threading.Thread(target=ros_spin_thread)
    ros_thread.daemon = True
    ros_thread.start()

    # Give the ROS 2 node a moment to initialize
    time.sleep(1)

    # 2. Start the room_navigation_node.py using subprocess
    try:
        print(f"Attempting to launch {ROOM_NAVIGATION_NODE_PATH}...")
        
        # Use a list of arguments for the subprocess call
        # Note: You might need to activate your ROS 2 environment first.
        # This assumes your current shell/environment is already sourced for ROS 2.
        
        # Method 1: Execute Python file directly
        #global navigation_node_process
        navigation_node_process = subprocess.Popen([sys.executable, ROOM_NAVIGATION_NODE_PATH], 
                                                   stdout=subprocess.PIPE, 
                                                   stderr=subprocess.PIPE, 
                                                   text=True)
        print(f"Navigation Node launched with PID: {navigation_node_process.pid}")

    except FileNotFoundError:
        print(f"ERROR: Navigation node not found at {ROOM_NAVIGATION_NODE_PATH}")
    except Exception as e:
        print(f"ERROR launching navigation node: {e}")


    # 3. Start the Flask App
    try:
        app.run(host='0.0.0.0', port=5000, debug=True, use_reloader=False)
    except KeyboardInterrupt:
        print("Flask app shutting down.")
    finally:
        # 4. Cleanup: Terminate the subprocess and shut down rclpy
        print("Starting cleanup...")
        if navigation_node_process and navigation_node_process.poll() is None:
            print(f"Terminating Navigation Node (PID: {navigation_node_process.pid})...")
            navigation_node_process.terminate()
            navigation_node_process.wait(timeout=5)
            
        if rclpy.ok():
            print("Shutting down ROS 2 context...")
            rclpy.shutdown()
            
        time.sleep(0.5)
        sys.exit(0)
