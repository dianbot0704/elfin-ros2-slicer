#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import wx
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster
import threading
import sys
import math

# ROS2 Node Setup
class CartesianPublisherNode(Node):
    def __init__(self):
        super().__init__('cartesian_goal_publisher')
        self.publisher_= self.create_publisher(PoseStamped,'/cart_goal', 10)
        self.tf_buffer_ = Buffer()
        self.tf_listener_ = TransformListener(self.tf_buffer_, self)
        self.tf_static_broadcaster_ = StaticTransformBroadcaster(self)
        
        # End Effector Pose Tracking
        self.ee_pose_callback = None 
        self.base_frame = 'elfin_base_link'
        self.ee_frame = 'elfin_end_link'
        
        # Setup a timer to periodically update the EE pose (e.g., every 0.1 seconds)
        # The timer will trigger the GUI to call get_ee_pose with the *current* desired display frame.
        self.ee_pose_timer = self.create_timer(0.1, self.periodic_update) 
        self.current_ee_display_frame = self.base_frame # Default display frame

        self.get_logger().info('ROS2 node started, ready to publish Cartesian goals.')

    def periodic_update(self):
        """Timer callback that triggers the pose update based on the current GUI setting."""
        if self.ee_pose_callback:
            # We pass the currently selected display frame to the GUI for the lookup
            self.get_ee_pose(self.current_ee_display_frame)

    # *** MODIFIED FUNCTION: Accepts frame_id dynamically ***
    def publish_goal(self, x, y, z, qx, qy, qz, qw, frame_id):
        goal = PoseStamped()
        
        # Sets the frame of reference based on the GUI selection
        goal.header.frame_id = frame_id
        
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

        self.publisher_.publish(goal)

    # --- Static TF Publisher ---
    def publish_static_tf(self, x, y, z, qx, qy, qz, qw):
        parent_frame = 'world'
        child_frame = 'elfin_base_link'

        # Simple normalization check (optional but good practice for quaternions)
        norm = math.sqrt(qx**2 + qy**2 + qz**2 + qw**2)
        if norm != 0:
            qx /= norm
            qy /= norm
            qz /= norm
            qw /= norm

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = parent_frame
        t.child_frame_id = child_frame

        # Translation
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z

        # Rotation (Quaternion)
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_static_broadcaster_.sendTransform(t)
        self.get_logger().info(f"Published static TF: '{parent_frame}' -> '{child_frame}'")
    
    # --- End-Effector Pose Lookup (MODIFIED) ---
    def get_ee_pose(self, target_frame):
        """Looks up the EE pose relative to the specified target_frame."""
        if not self.ee_pose_callback:
            return

        try:
            # Look up the transform from the target_frame to the end-effector frame
            transform = self.tf_buffer_.lookup_transform(
                target_frame, # Source frame: what the pose is relative to
                self.ee_frame, # Target frame: the end effector
                rclpy.time.Time(), # Get the latest available transform
                timeout=rclpy.duration.Duration(seconds=0.05)
            )
            
            # Extract position and orientation
            pos = transform.transform.translation
            rot = transform.transform.rotation
            
            # Pass data back to the GUI for display
            self.ee_pose_callback(pos.x, pos.y, pos.z, rot.x, rot.y, rot.z, rot.w, target_frame)

        except Exception as ex:
            pass # Keep silent if transform isn't available yet

# GUI Application
class PublisherFrame(wx.Frame):
    def __init__(self, parent, title, ros_node):
        super(PublisherFrame, self).__init__(parent, title=title, size=(1500, 750)) 
        self.ros_node = ros_node
        self.ros_node.ee_pose_callback = self.update_ee_display
        
        # Maps radio button index to the ROS frame ID
        self.display_frame_map = {
            0: self.ros_node.base_frame,  # 'elfin_base_link'
            1: 'world'
        }
        
        self.display_init()

    def display_init(self):
        panel = wx.Panel(self)
        main_sizer = wx.BoxSizer(wx.HORIZONTAL)
        
        # --- Section 1: Cartesian Goal Publisher ---
        self.setup_goal_publisher_section(panel, main_sizer)
        
        # Add visual separator between sections
        main_sizer.Add(wx.StaticLine(panel, style=wx.VERTICAL), 0, wx.EXPAND | wx.LEFT | wx.RIGHT, 15)
        
        # --- Section 2: Static TF Publisher ---
        self.setup_static_tf_section(panel, main_sizer)
        
        # Add visual separator between sections
        main_sizer.Add(wx.StaticLine(panel, style=wx.VERTICAL), 0, wx.EXPAND | wx.LEFT | wx.RIGHT, 15)
        
        # --- Section 3: End-Effector Pose Display ---
        self.setup_ee_display_section(panel, main_sizer)

        panel.SetSizer(main_sizer)
        self.Fit() # Adjust frame size to fit all content

    def setup_goal_publisher_section(self, panel, main_sizer):
        """Sets up the Cartesian Goal publisher controls in a vertical box sizer."""
        
        section_sizer = wx.BoxSizer(wx.VERTICAL)
        
        # Title
        title_font = wx.Font(12, wx.FONTFAMILY_DEFAULT, wx.FONTSTYLE_NORMAL, wx.FONTWEIGHT_BOLD)
        title = wx.StaticText(panel, label="1. Cartesian Goal Publisher")
        title.SetFont(title_font)
        section_sizer.Add(title, 0, wx.ALL | wx.ALIGN_LEFT, 10)
        
        # Frame Selection Radios
        self.goal_frame_selection = wx.RadioBox(
            panel, label="Goal Frame of Reference",
            choices=["Local (elfin_base_link)", "Global (world)"],
            majorDimension=1, style=wx.RA_SPECIFY_COLS
        )
        self.goal_frame_selection.SetSelection(0) # Default to Local
        section_sizer.Add(self.goal_frame_selection, 0, wx.ALL | wx.EXPAND, 10)

        goal_sizer = wx.GridBagSizer(5, 5)

        # Position Inputs
        goal_sizer.Add(wx.StaticText(panel, label="Position (meters)"), pos=(0, 0), flag=wx.LEFT, border=10)
        goal_sizer.Add(wx.StaticLine(panel), pos=(1, 0), span=(1, 3), flag=wx.EXPAND | wx.TOP | wx.BOTTOM, border=5)

        self.x_ctrl = self.create_input(panel, goal_sizer, "X:", "0.50", 2)
        self.y_ctrl = self.create_input(panel, goal_sizer, "Y:", "0.40", 3)
        self.z_ctrl = self.create_input(panel, goal_sizer, "Z:", "0.30", 4)
        
        # Orientation Inputs
        goal_sizer.Add(wx.StaticText(panel, label="Orientation (Quaternion)"), pos=(5, 0), flag=wx.LEFT | wx.TOP, border=10)
        goal_sizer.Add(wx.StaticLine(panel), pos=(6, 0), span=(1, 3), flag=wx.EXPAND | wx.TOP | wx.BOTTOM, border=5)

        self.qx_ctrl = self.create_input(panel, goal_sizer, "Qx:", "0.00", 7)
        self.qy_ctrl = self.create_input(panel, goal_sizer, "Qy:", "1.00", 8)
        self.qz_ctrl = self.create_input(panel, goal_sizer, "Qz:", "0.00", 9)
        self.qw_ctrl = self.create_input(panel, goal_sizer, "Qw:", "0.00", 10)

        # Button
        publish_btn = wx.Button(panel, label="PUBLISH GOAL")
        publish_btn.Bind(wx.EVT_BUTTON, self.OnPublish)
        goal_sizer.Add(publish_btn, pos=(11, 0), span=(1, 3), flag=wx.EXPAND | wx.ALL, border=10)
        
        section_sizer.Add(goal_sizer, 0, wx.EXPAND | wx.LEFT | wx.RIGHT, 10)
        main_sizer.Add(section_sizer, 1, wx.EXPAND | wx.ALL, 5)

    def setup_static_tf_section(self, panel, main_sizer):
        """Sets up the Static TF publisher controls in a vertical box sizer."""
        
        section_sizer = wx.BoxSizer(wx.VERTICAL)
        tf_sizer = wx.GridBagSizer(5, 5)
        
        # Title
        title_font = wx.Font(12, wx.FONTFAMILY_DEFAULT, wx.FONTSTYLE_NORMAL, wx.FONTWEIGHT_BOLD)
        title = wx.StaticText(panel, label="2. Set Robot Base Origin")
        title.SetFont(title_font)
        section_sizer.Add(title, 0, wx.ALL | wx.ALIGN_LEFT, 10)

        # Position Inputs for TF
        tf_sizer.Add(wx.StaticText(panel, label="Translation (meters)"), pos=(0, 0), flag=wx.LEFT, border=10)

        self.tf_x_ctrl = self.create_input(panel, tf_sizer, "X:", "0.00", 1)
        self.tf_y_ctrl = self.create_input(panel, tf_sizer, "Y:", "1.00", 2)
        self.tf_z_ctrl = self.create_input(panel, tf_sizer, "Z:", "0.00", 3)
        
        # Orientation Inputs for TF
        tf_sizer.Add(wx.StaticText(panel, label="Rotation (Quaternion)"), pos=(4, 0), flag=wx.LEFT | wx.TOP, border=10)

        self.tf_qx_ctrl = self.create_input(panel, tf_sizer, "Qx:", "0.00", 5)
        self.tf_qy_ctrl = self.create_input(panel, tf_sizer, "Qy:", "0.00", 6)
        self.tf_qz_ctrl = self.create_input(panel, tf_sizer, "Qz:", "0.00", 7)
        self.tf_qw_ctrl = self.create_input(panel, tf_sizer, "Qw:", "1.00", 8)

        # Button
        publish_tf_btn = wx.Button(panel, label="PUBLISH STATIC TF")
        publish_tf_btn.Bind(wx.EVT_BUTTON, self.OnPublishStaticTF)
        tf_sizer.Add(publish_tf_btn, pos=(9, 0), span=(1, 3), flag=wx.EXPAND | wx.ALL, border=10)
        
        section_sizer.Add(tf_sizer, 0, wx.EXPAND | wx.LEFT | wx.RIGHT, 10)
        main_sizer.Add(section_sizer, 1, wx.EXPAND | wx.ALL, 5)

    def setup_ee_display_section(self, panel, main_sizer):
        """Sets up the End-Effector pose display in a vertical box sizer."""
        
        section_sizer = wx.BoxSizer(wx.VERTICAL)
        ee_sizer = wx.GridBagSizer(5, 5)

        # Title (Will be updated dynamically)
        self.ee_title = wx.StaticText(panel, label=f"3. End-Effector Pose")
        title_font = wx.Font(12, wx.FONTFAMILY_DEFAULT, wx.FONTSTYLE_NORMAL, wx.FONTWEIGHT_BOLD)
        self.ee_title.SetFont(title_font)
        section_sizer.Add(self.ee_title, 0, wx.ALL | wx.ALIGN_LEFT, 10)
        
        # *** NEW: EE Display Frame Selection Radios ***
        self.ee_frame_selection = wx.RadioBox(
            panel, label="Display Pose Relative To",
            choices=["Robot Origin (elfin_base_link)", "World Frame (world)"],
            majorDimension=1, style=wx.RA_SPECIFY_COLS
        )
        self.ee_frame_selection.SetSelection(0) # Default to Robot Origin
        self.ee_frame_selection.Bind(wx.EVT_RADIOBOX, self.OnEEFrameSelectionChange)
        section_sizer.Add(self.ee_frame_selection, 0, wx.ALL | wx.EXPAND, 10)
        # ----------------------------------------------
        
        display_style = wx.TE_READONLY | wx.TE_CENTRE
        
        # Labels for Position
        ee_sizer.Add(wx.StaticText(panel, label="Position (m)"), pos=(0, 0), flag=wx.LEFT | wx.ALIGN_CENTER_VERTICAL, border=10)
        self.ee_x_display = wx.TextCtrl(panel, value="---", style=display_style)
        self.ee_y_display = wx.TextCtrl(panel, value="---", style=display_style)
        self.ee_z_display = wx.TextCtrl(panel, value="---", style=display_style)
        
        ee_sizer.Add(wx.StaticText(panel, label="X:"), pos=(1, 0), flag=wx.LEFT | wx.ALIGN_CENTER_VERTICAL, border=10)
        ee_sizer.Add(self.ee_x_display, pos=(1, 1), span=(1, 2), flag=wx.EXPAND | wx.RIGHT, border=10)
        ee_sizer.Add(wx.StaticText(panel, label="Y:"), pos=(2, 0), flag=wx.LEFT | wx.ALIGN_CENTER_VERTICAL, border=10)
        ee_sizer.Add(self.ee_y_display, pos=(2, 1), span=(1, 2), flag=wx.EXPAND | wx.RIGHT, border=10)
        ee_sizer.Add(wx.StaticText(panel, label="Z:"), pos=(3, 0), flag=wx.LEFT | wx.ALIGN_CENTER_VERTICAL, border=10)
        ee_sizer.Add(self.ee_z_display, pos=(3, 1), span=(1, 2), flag=wx.EXPAND | wx.RIGHT, border=10)

        ee_sizer.Add(wx.StaticLine(panel), pos=(4, 0), span=(1, 3), flag=wx.EXPAND | wx.TOP | wx.BOTTOM, border=5)
        
        # Labels for Orientation
        ee_sizer.Add(wx.StaticText(panel, label="Orientation (Quat)"), pos=(5, 0), flag=wx.LEFT | wx.ALIGN_CENTER_VERTICAL, border=10)
        self.ee_qx_display = wx.TextCtrl(panel, value="---", style=display_style)
        self.ee_qy_display = wx.TextCtrl(panel, value="---", style=display_style)
        self.ee_qz_display = wx.TextCtrl(panel, value="---", style=display_style)
        self.ee_qw_display = wx.TextCtrl(panel, value="---", style=display_style)

        ee_sizer.Add(wx.StaticText(panel, label="Qx:"), pos=(6, 0), flag=wx.LEFT | wx.ALIGN_CENTER_VERTICAL, border=10)
        ee_sizer.Add(self.ee_qx_display, pos=(6, 1), span=(1, 2), flag=wx.EXPAND | wx.RIGHT, border=10)
        ee_sizer.Add(wx.StaticText(panel, label="Qy:"), pos=(7, 0), flag=wx.LEFT | wx.ALIGN_CENTER_VERTICAL, border=10)
        ee_sizer.Add(self.ee_qy_display, pos=(7, 1), span=(1, 2), flag=wx.EXPAND | wx.RIGHT, border=10)
        ee_sizer.Add(wx.StaticText(panel, label="Qz:"), pos=(8, 0), flag=wx.LEFT | wx.ALIGN_CENTER_VERTICAL, border=10)
        ee_sizer.Add(self.ee_qz_display, pos=(8, 1), span=(1, 2), flag=wx.EXPAND | wx.RIGHT, border=10)
        ee_sizer.Add(wx.StaticText(panel, label="Qw:"), pos=(9, 0), flag=wx.LEFT | wx.ALIGN_CENTER_VERTICAL, border=10)
        ee_sizer.Add(self.ee_qw_display, pos=(9, 1), span=(1, 2), flag=wx.EXPAND | wx.RIGHT, border=10)

        section_sizer.Add(ee_sizer, 0, wx.EXPAND | wx.LEFT | wx.RIGHT, 10)
        main_sizer.Add(section_sizer, 1, wx.EXPAND | wx.ALL, 5)

    # *** NEW HANDLER: Updates the ROS node's desired display frame ***
    def OnEEFrameSelectionChange(self, event):
        """Handles the EE Display frame selection change."""
        selected_index = self.ee_frame_selection.GetSelection()
        new_frame = self.display_frame_map[selected_index]
        
        # Update the ROS node's state so the next timer tick uses the new frame
        self.ros_node.current_ee_display_frame = new_frame

    def create_input(self, panel, sizer, label_text, default_value, row):
        """Helper function to create a label and text control."""
        label = wx.StaticText(panel, label=label_text)
        sizer.Add(label, pos=(row, 0), flag=wx.LEFT | wx.ALIGN_CENTER_VERTICAL, border=10)
        
        text_ctrl = wx.TextCtrl(panel, value=default_value)
        sizer.Add(text_ctrl, pos=(row, 1), span=(1, 2), flag=wx.EXPAND | wx.RIGHT, border=10)
        return text_ctrl

    # --- OnPublish (Modified to use goal_frame_selection) ---
    def OnPublish(self, event):
        """Handles the button click event: reads fields and publishes goal."""
        try:
            # Determine the selected frame ID for the GOAL
            selected_index = self.goal_frame_selection.GetSelection()
            if selected_index == 0:
                # Local Goal: coordinates are relative to the robot base
                frame_id = self.ros_node.base_frame  # 'elfin_base_link'
            else:
                # Global Goal: coordinates are absolute in the world
                frame_id = 'world'
            
            # Read coordinates
            x = float(self.x_ctrl.GetValue())
            y = float(self.y_ctrl.GetValue())
            z = float(self.z_ctrl.GetValue())
            
            qx = float(self.qx_ctrl.GetValue())
            qy = float(self.qy_ctrl.GetValue())
            qz = float(self.qz_ctrl.GetValue())
            qw = float(self.qw_ctrl.GetValue())

            # Pass the frame_id to the publish function
            self.ros_node.publish_goal(x, y, z, qx, qy, qz, qw, frame_id)
            wx.MessageBox(f"Goal published successfully in frame: {frame_id}!", "Success", wx.OK | wx.ICON_INFORMATION)
            
        except ValueError:
            wx.MessageBox("Invalid input. Please enter valid numbers for all fields.", "Error", wx.OK | wx.ICON_ERROR)
        except Exception as e:
            wx.MessageBox(f"An unexpected error occurred: {e}", "Error", wx.OK | wx.ICON_ERROR)

    # --- Publish Static TF Handler (No Change) ---
    def OnPublishStaticTF(self, event):
        """Handles the button click event: reads fields and publishes static TF."""
        try:
            x = float(self.tf_x_ctrl.GetValue())
            y = float(self.tf_y_ctrl.GetValue())
            z = float(self.tf_z_ctrl.GetValue())
            
            qx = float(self.tf_qx_ctrl.GetValue())
            qy = float(self.tf_qy_ctrl.GetValue())
            qz = float(self.tf_qz_ctrl.GetValue())
            qw = float(self.tf_qw_ctrl.GetValue())

            self.ros_node.publish_static_tf(x, y, z, qx, qy, qz, qw)
            wx.MessageBox(f"Robot base origin changed successfully!", "Success", wx.OK | wx.ICON_INFORMATION)
            
        except ValueError:
            wx.MessageBox("Invalid input. Please enter valid numbers for all TF fields.", "Error", wx.OK | wx.ICON_ERROR)
        except Exception as e:
            wx.MessageBox(f"An unexpected error occurred: {e}", "Error", wx.OK | wx.ICON_ERROR)

    # --- Update EE Display from ROS Thread (MODIFIED to accept frame_id) ---
    def update_ee_display(self, x, y, z, qx, qy, qz, qw, frame_id):
        """Updates the text controls for the end-effector pose. Called by the ROS node's timer."""
        # Use wx.CallAfter to safely update the GUI from the non-GUI thread
        wx.CallAfter(self._update_display_safe, x, y, z, qx, qy, qz, qw)

    def _update_display_safe(self, x, y, z, qx, qy, qz, qw):
        """The actual function to update the display controls."""
        self.ee_x_display.SetValue(f"{x:.3f}")
        self.ee_y_display.SetValue(f"{y:.3f}")
        self.ee_z_display.SetValue(f"{z:.3f}")
        
        self.ee_qx_display.SetValue(f"{qx:.3f}")
        self.ee_qy_display.SetValue(f"{qy:.3f}")
        self.ee_qz_display.SetValue(f"{qz:.3f}")
        self.ee_qw_display.SetValue(f"{qw:.3f}")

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
    frame = PublisherFrame(None, "Elfin Cartesian Goal/TF Tool", ros_node)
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