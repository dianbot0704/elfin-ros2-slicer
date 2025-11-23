#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import wx
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs
import threading
import sys

# ROS2 Node Setup
class CartesianPublisherNode(Node):
    def __init__(self):
        super().__init__('cartesian_goal_publisher')
        self.publisher_= self.create_publisher(PoseStamped,'/cart_goal', 10)
        self.tf_buffer_ = Buffer()
        self.tf_listener_ = TransformListener(self.tf_buffer_, self)
        self.get_logger().info('ROS2 node started, ready to publish to /cart_goal')

    def publish_goal(self, x, y, z, qx, qy, qz, qw):
        goal = PoseStamped()
        goal.header.frame_id = 'world'
        goal.header.stamp = self.get_clock().now().to_msg()

        # Position
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.position.z = z

        # Orientation
        goal.pose.orientation.x = qx
        goal.pose.orientation.y = qy
        goal.pose.orientation.z = qz
        goal.pose.orientation.w = qw

        target_frame = 'elfin_base_link'
        try:
            transformed_goal = self.tf_buffer_.transform(
                goal,
                target_frame,
                timeout=rclpy.duration.Duration(seconds=1.0) # Add a timeout for safety
            )
            
            # 3. PUBLISH
            self.publisher_.publish(transformed_goal)
            self.get_logger().info(f"Published goal: x={transformed_goal.pose.position.x:.2f}, y={transformed_goal.pose.position.y:.2f}, z={transformed_goal.pose.position.z:.2f} (in {target_frame})")

        except Exception as ex:
            self.get_logger().error(f"Failed to transform pose to '{target_frame}': {ex}")

# GUI Application
class PublisherFrame(wx.Frame):
    def __init__(self, parent, title, ros_node):
        super(PublisherFrame, self).__init__(parent, title=title, size=(350, 500))
        self.ros_node = ros_node
        self.display_init()

    def display_init(self):
        panel = wx.Panel(self)
        sizer = wx.GridBagSizer(5, 5)

        # Labels and Text Controls
        font = wx.Font(10, wx.FONTFAMILY_DEFAULT, wx.FONTSTYLE_NORMAL, wx.FONTWEIGHT_BOLD)

        # Position Inputs
        sizer.Add(wx.StaticText(panel, label="Position (meters)"), pos=(0, 0), flag=wx.LEFT, border=10)
        sizer.Add(wx.StaticLine(panel), pos=(1, 0), span=(1, 3), flag=wx.EXPAND | wx.TOP | wx.BOTTOM, border=5)

        self.x_ctrl = self.create_input(panel, sizer, "X:", "0.50", 2)
        self.y_ctrl = self.create_input(panel, sizer, "Y:", "0.40", 3)
        self.z_ctrl = self.create_input(panel, sizer, "Z:", "0.30", 4)
        
        # Orientation Inputs (Using common default for pointing straight forward/down)
        sizer.Add(wx.StaticText(panel, label="Orientation (Quaternion)"), pos=(5, 0), flag=wx.LEFT | wx.TOP, border=10)
        sizer.Add(wx.StaticLine(panel), pos=(6, 0), span=(1, 3), flag=wx.EXPAND | wx.TOP | wx.BOTTOM, border=5)

        self.qx_ctrl = self.create_input(panel, sizer, "Qx:", "0.00", 7)
        self.qy_ctrl = self.create_input(panel, sizer, "Qy:", "0.707", 8) # Example orientation
        self.qz_ctrl = self.create_input(panel, sizer, "Qz:", "0.00", 9)
        self.qw_ctrl = self.create_input(panel, sizer, "Qw:", "0.707", 10)

        # --- Button ---
        publish_btn = wx.Button(panel, label="PUBLISH GOAL")
        publish_btn.Bind(wx.EVT_BUTTON, self.OnPublish)
        sizer.Add(publish_btn, pos=(11, 0), span=(1, 3), flag=wx.EXPAND | wx.ALL, border=10)

        panel.SetSizerAndFit(sizer)

    def create_input(self, panel, sizer, label_text, default_value, row):
        """Helper function to create a label and text control."""
        label = wx.StaticText(panel, label=label_text)
        sizer.Add(label, pos=(row, 0), flag=wx.LEFT | wx.ALIGN_CENTER_VERTICAL, border=10)
        
        text_ctrl = wx.TextCtrl(panel, value=default_value)
        sizer.Add(text_ctrl, pos=(row, 1), span=(1, 2), flag=wx.EXPAND | wx.RIGHT, border=10)
        return text_ctrl

    def OnPublish(self, event):
        """Handles the button click event: reads fields and publishes goal."""
        try:
            # Read and convert position values
            x = float(self.x_ctrl.GetValue())
            y = float(self.y_ctrl.GetValue())
            z = float(self.z_ctrl.GetValue())
            
            # Read and convert orientation values
            qx = float(self.qx_ctrl.GetValue())
            qy = float(self.qy_ctrl.GetValue())
            qz = float(self.qz_ctrl.GetValue())
            qw = float(self.qw_ctrl.GetValue())

            self.ros_node.publish_goal(x, y, z, qx, qy, qz, qw)
            wx.MessageBox("Goal published successfully!", "Success", wx.OK | wx.ICON_INFORMATION)
            
        except ValueError:
            wx.MessageBox("Invalid input. Please enter valid numbers for all fields.", "Error", wx.OK | wx.ICON_ERROR)
        except Exception as e:
            wx.MessageBox(f"An unexpected error occurred: {e}", "Error", wx.OK | wx.ICON_ERROR)

# This function runs the ROS 2 executor in a separate thread
def ros_spin_thread(node):
    rclpy.spin(node)

def main():
    # Initialize ROS 2 context
    rclpy.init(args=sys.argv)
    
    # Instantiate the ROS 2 node
    ros_node = CartesianPublisherNode()
    
    # Start the ROS 2 executor in a separate thread so the GUI remains responsive
    executor_thread = threading.Thread(target=ros_spin_thread, args=(ros_node,))
    executor_thread.start()

    # Initialize wxPython application
    app = wx.App(False)
    frame = PublisherFrame(None, "Elfin Cartesian Goal Publisher", ros_node)
    frame.Show(True)
    app.MainLoop() # This blocks until the GUI is closed

    # Cleanup after GUI closes
    ros_node.destroy_node()
    rclpy.shutdown()
    executor_thread.join() # Wait for the ROS thread to finish

if __name__ == '__main__':
    # Ensure wxPython is installed: pip install wxPython
    try:
        main()
    except Exception as e:
        print(f"Application error: {e}")