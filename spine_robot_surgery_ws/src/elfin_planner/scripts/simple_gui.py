#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import wx
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseStamped, PoseArray, TransformStamped
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool # Standard service for On/Off
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster
import threading
import sys
import math
import numpy as np

# ROS2 Node Setup
class RobotController(Node):
    def __init__(self):
        super().__init__('robot_controller')
        self.publisher_= self.create_publisher(PoseStamped,'/cart_goal', 10)
        self.path_publisher_ = self.create_publisher(PoseArray, '/cart_path_goal', 10)
        self.joint_publisher_ = self.create_publisher(JointState, '/joint_goal', 10)
        
        # --- NEW: Service Clients for Elfin Hardware ---
        # These match the naming convention in the original driver script
        self.enable_client = self.create_client(SetBool, '/enable_robot')
        self.disable_client = self.create_client(SetBool, '/disable_robot')
        self.clear_fault_client = self.create_client(SetBool, '/clear_fault')
        
        self.tf_buffer_ = Buffer()
        self.tf_listener_ = TransformListener(self.tf_buffer_, self)
        self.tf_static_broadcaster_ = StaticTransformBroadcaster(self)
        
        self.ee_pose_callback = None 
        self.base_frame = 'elfin_base_link'
        self.ee_frame = 'elfin_end_link'
        
        self.ee_pose_timer = self.create_timer(0.1, self.periodic_update) 
        self.current_ee_display_frame = self.base_frame 

        self.get_logger().info('ROS2 node started with Hardware Control Clients.')

    # --- NEW: Service Call Wrapper ---
    def call_trigger_service(self, client, label):
        if not client.wait_for_service(timeout_sec=1.0):
            return False, f"{label} service not available"
        
        req = SetBool.Request()
        req.data = True
        future = client.call_async(req)
        return future, "Executing..."

    def periodic_update(self):
        if self.ee_pose_callback:
            self.get_ee_pose(self.current_ee_display_frame)

    def publish_joint(self, j1, j2, j3, j4, j5, j6):
        robot_state = JointState()
        robot_state.header.stamp = self.get_clock().now().to_msg()
        robot_state.name = ['elfin_joint1', 'elfin_joint2', 'elfin_joint3', 'elfin_joint4', 'elfin_joint5', 'elfin_joint6']
        robot_state.position = [np.deg2rad(j1), np.deg2rad(j2), np.deg2rad(j3), np.deg2rad(j4), np.deg2rad(j5), np.deg2rad(j6)]
        self.joint_publisher_.publish(robot_state)

    def publish_goal(self, x, y, z, qx, qy, qz, qw, frame_id):
        q = np.array([qx, qy, qz, qw])
        norm = np.linalg.norm(q)
        q = q / norm if norm != 0 else [0.0, 0.0, 0.0, 1.0]
        [qx, qy, qz, qw] = q
        
        goal = PoseStamped()
        goal.header.frame_id = frame_id
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.position.z = z
        goal.pose.orientation.x = qx
        goal.pose.orientation.y = qy
        goal.pose.orientation.z = qz
        goal.pose.orientation.w = qw
        self.publisher_.publish(goal)

    def publish_path_point(self, path_points):
        goal_path = PoseArray()
        goal_path.header.frame_id = path_points[0]['frame']
        goal_path.header.stamp = self.get_clock().now().to_msg()
        for point in path_points:
            pose = Pose()
            pose.position.x = point['x']; pose.position.y = point['y']; pose.position.z = point['z']
            pose.orientation.x = point['qx']; pose.orientation.y = point['qy']; pose.orientation.z = point['qz']; pose.orientation.w = point['qw']
            goal_path.poses.append(pose)
        self.path_publisher_.publish(goal_path)

    def publish_static_tf(self, x, y, z, qx, qy, qz, qw):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'world'
        t.child_frame_id = 'elfin_base_link'
        t.transform.translation.x = x; t.transform.translation.y = y; t.transform.translation.z = z
        t.transform.rotation.x = qx; t.transform.rotation.y = qy; t.transform.rotation.z = qz; t.transform.rotation.w = qw
        self.tf_static_broadcaster_.sendTransform(t)

    def get_ee_pose(self, target_frame):
        if not self.ee_pose_callback: return
        try:
            transform = self.tf_buffer_.lookup_transform(target_frame, self.ee_frame, rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.05))
            pos = transform.transform.translation
            rot = transform.transform.rotation
            self.ee_pose_callback(pos.x, pos.y, pos.z, rot.x, rot.y, rot.z, rot.w, target_frame)
        except Exception: pass

# GUI Application
class PublisherFrame(wx.Frame):
    def __init__(self, parent, title, ros_node):
        super(PublisherFrame, self).__init__(parent, title=title, size=(1600, 900)) 
        self.ros_node = ros_node
        self.ros_node.ee_pose_callback = self.update_ee_display
        self.display_frame_map = {0: self.ros_node.base_frame, 1: 'world'}
        self.path_points = []
        self.display_init()

    def display_init(self):
        panel = wx.Panel(self)
        main_sizer = wx.BoxSizer(wx.VERTICAL) # Top level vertical
        
        # --- TOP BAR: Hardware Control Buttons ---
        hw_sizer = wx.StaticBoxSizer(wx.HORIZONTAL, panel, "Hardware Power Control")
        
        self.btn_servo_on = wx.Button(panel, label="SERVO ON")
        self.btn_servo_on.SetBackgroundColour(wx.Colour(144, 238, 144)) # Light Green
        self.btn_servo_on.Bind(wx.EVT_BUTTON, lambda evt: self.OnHardwareService(self.ros_node.enable_client, "Servo On"))
        
        self.btn_servo_off = wx.Button(panel, label="SERVO OFF")
        self.btn_servo_off.SetBackgroundColour(wx.Colour(255, 182, 193)) # Light Pink
        self.btn_servo_off.Bind(wx.EVT_BUTTON, lambda evt: self.OnHardwareService(self.ros_node.disable_client, "Servo Off"))
        
        self.btn_clear_fault = wx.Button(panel, label="CLEAR FAULT")
        self.btn_clear_fault.Bind(wx.EVT_BUTTON, lambda evt: self.OnHardwareService(self.ros_node.clear_fault_client, "Clear Fault"))
        
        hw_sizer.Add(self.btn_servo_on, 1, wx.ALL | wx.EXPAND, 10)
        hw_sizer.Add(self.btn_servo_off, 1, wx.ALL | wx.EXPAND, 10)
        hw_sizer.Add(self.btn_clear_fault, 1, wx.ALL | wx.EXPAND, 10)
        
        main_sizer.Add(hw_sizer, 0, wx.EXPAND | wx.ALL, 10)

        # --- Middle Section: Existing Tools ---
        tool_sizer = wx.BoxSizer(wx.HORIZONTAL)
        
        self.setup_goal_publisher_section(panel, tool_sizer)
        tool_sizer.Add(wx.StaticLine(panel, style=wx.VERTICAL), 0, wx.EXPAND | wx.LEFT | wx.RIGHT, 15)
        self.setup_path_list_section(panel, tool_sizer)
        tool_sizer.Add(wx.StaticLine(panel, style=wx.VERTICAL), 0, wx.EXPAND | wx.LEFT | wx.RIGHT, 15)
        self.setup_static_tf_section(panel, tool_sizer)
        tool_sizer.Add(wx.StaticLine(panel, style=wx.VERTICAL), 0, wx.EXPAND | wx.LEFT | wx.RIGHT, 15)
        self.setup_ee_display_section(panel, tool_sizer)

        main_sizer.Add(tool_sizer, 1, wx.EXPAND)
        panel.SetSizer(main_sizer)
        self.Fit()

    # --- NEW: Service Handler ---
    def OnHardwareService(self, client, label):
        future, msg = self.ros_node.call_trigger_service(client, label)
        if future == False:
            wx.MessageBox(msg, "Error", wx.ICON_ERROR)
        else:
            # We don't block the UI, but you could add a status bar update here
            print(f"Service {label} sent...")

    def setup_goal_publisher_section(self, panel, main_sizer):
        section_sizer = wx.BoxSizer(wx.VERTICAL)
        title = wx.StaticText(panel, label="1. Cartesian Goal Publisher")
        title.SetFont(wx.Font(12, wx.FONTFAMILY_DEFAULT, wx.FONTSTYLE_NORMAL, wx.FONTWEIGHT_BOLD))
        section_sizer.Add(title, 0, wx.ALL, 10)
        
        self.goal_frame_selection = wx.RadioBox(panel, label="Frame", choices=["Local", "Global"])
        section_sizer.Add(self.goal_frame_selection, 0, wx.ALL | wx.EXPAND, 10)

        goal_sizer = wx.GridBagSizer(5, 5)
        self.x_ctrl = self.create_input(panel, goal_sizer, "X:", "0.50", 1)
        self.y_ctrl = self.create_input(panel, goal_sizer, "Y:", "0.40", 2)
        self.z_ctrl = self.create_input(panel, goal_sizer, "Z:", "0.30", 3)
        self.qx_ctrl = self.create_input(panel, goal_sizer, "Qx:", "0.00", 4)
        self.qy_ctrl = self.create_input(panel, goal_sizer, "Qy:", "1.00", 5)
        self.qz_ctrl = self.create_input(panel, goal_sizer, "Qz:", "0.00", 6)
        self.qw_ctrl = self.create_input(panel, goal_sizer, "Qw:", "0.00", 7)

        publish_btn = wx.Button(panel, label="PUBLISH SINGLE GOAL")
        publish_btn.Bind(wx.EVT_BUTTON, self.OnPublish)
        goal_sizer.Add(publish_btn, pos=(8, 0), span=(1, 3), flag=wx.EXPAND | wx.ALL, border=10)
        
        add_path_btn = wx.Button(panel, label="ADD TO PATH LIST ↓")
        add_path_btn.SetBackgroundColour(wx.Colour(220, 255, 220))
        add_path_btn.Bind(wx.EVT_BUTTON, self.OnAddToPath)
        goal_sizer.Add(add_path_btn, pos=(9, 0), span=(1, 3), flag=wx.EXPAND | wx.ALL, border=10)

        home_btn = wx.Button(panel, label="HOME")
        home_btn.SetBackgroundColour(wx.Colour(255, 200, 100))
        home_btn.Bind(wx.EVT_BUTTON, self.OnHome)
        goal_sizer.Add(home_btn, pos=(10, 0), span=(1, 3), flag=wx.EXPAND | wx.ALL, border=10)

        section_sizer.Add(goal_sizer, 0, wx.EXPAND | wx.LEFT | wx.RIGHT, 10)
        main_sizer.Add(section_sizer, 1, wx.EXPAND | wx.ALL, 5)

    def setup_path_list_section(self, panel, main_sizer):
        section_sizer = wx.BoxSizer(wx.VERTICAL)
        title = wx.StaticText(panel, label="2. Path Sequence")
        title.SetFont(wx.Font(12, wx.FONTFAMILY_DEFAULT, wx.FONTSTYLE_NORMAL, wx.FONTWEIGHT_BOLD))
        section_sizer.Add(title, 0, wx.ALL, 10)
        self.path_listbox = wx.ListBox(panel, size=(-1, 300), style=wx.LB_SINGLE)
        section_sizer.Add(self.path_listbox, 1, wx.EXPAND | wx.ALL, 10)
        btn_sizer = wx.BoxSizer(wx.HORIZONTAL)
        clear_btn = wx.Button(panel, label="Clear List"); clear_btn.Bind(wx.EVT_BUTTON, self.OnClearPath)
        run_btn = wx.Button(panel, label="PUBLISH PATH"); run_btn.SetBackgroundColour(wx.Colour(100, 200, 255)); run_btn.Bind(wx.EVT_BUTTON, self.OnPublishPath)
        btn_sizer.Add(clear_btn, 1, wx.ALL, 5); btn_sizer.Add(run_btn, 1, wx.ALL, 5)
        section_sizer.Add(btn_sizer, 0, wx.EXPAND)
        main_sizer.Add(section_sizer, 1, wx.EXPAND | wx.ALL, 5)

    def setup_static_tf_section(self, panel, main_sizer):
        section_sizer = wx.BoxSizer(wx.VERTICAL)
        tf_sizer = wx.GridBagSizer(5, 5)
        title = wx.StaticText(panel, label="3. Set Robot Base Origin")
        title.SetFont(wx.Font(12, wx.FONTFAMILY_DEFAULT, wx.FONTSTYLE_NORMAL, wx.FONTWEIGHT_BOLD))
        section_sizer.Add(title, 0, wx.ALL, 10)
        self.tf_x_ctrl = self.create_input(panel, tf_sizer, "X:", "0.00", 1)
        self.tf_y_ctrl = self.create_input(panel, tf_sizer, "Y:", "1.00", 2)
        self.tf_z_ctrl = self.create_input(panel, tf_sizer, "Z:", "0.00", 3)
        self.tf_qx_ctrl = self.create_input(panel, tf_sizer, "Qx:", "0.00", 5)
        self.tf_qy_ctrl = self.create_input(panel, tf_sizer, "Qy:", "0.00", 6)
        self.tf_qz_ctrl = self.create_input(panel, tf_sizer, "Qz:", "0.00", 7)
        self.tf_qw_ctrl = self.create_input(panel, tf_sizer, "Qw:", "1.00", 8)
        publish_tf_btn = wx.Button(panel, label="PUBLISH STATIC TF"); publish_tf_btn.Bind(wx.EVT_BUTTON, self.OnPublishStaticTF)
        tf_sizer.Add(publish_tf_btn, pos=(9, 0), span=(1, 3), flag=wx.EXPAND | wx.ALL, border=10)
        section_sizer.Add(tf_sizer, 0, wx.EXPAND | wx.LEFT | wx.RIGHT, 10)
        main_sizer.Add(section_sizer, 1, wx.EXPAND | wx.ALL, 5)

    def setup_ee_display_section(self, panel, main_sizer):
        section_sizer = wx.BoxSizer(wx.VERTICAL)
        ee_sizer = wx.GridBagSizer(5, 5)
        self.ee_title = wx.StaticText(panel, label=f"4. End-Effector Pose")
        self.ee_title.SetFont(wx.Font(12, wx.FONTFAMILY_DEFAULT, wx.FONTSTYLE_NORMAL, wx.FONTWEIGHT_BOLD))
        section_sizer.Add(self.ee_title, 0, wx.ALL, 10)
        self.ee_frame_selection = wx.RadioBox(panel, label="Relative To", choices=["Robot Origin", "World Frame"])
        self.ee_frame_selection.Bind(wx.EVT_RADIOBOX, self.OnEEFrameSelectionChange)
        section_sizer.Add(self.ee_frame_selection, 0, wx.ALL | wx.EXPAND, 10)
        display_style = wx.TE_READONLY | wx.TE_CENTRE
        self.ee_x_display = wx.TextCtrl(panel, style=display_style); self.ee_y_display = wx.TextCtrl(panel, style=display_style); self.ee_z_display = wx.TextCtrl(panel, style=display_style)
        self.ee_qx_display = wx.TextCtrl(panel, style=display_style); self.ee_qy_display = wx.TextCtrl(panel, style=display_style); self.ee_qz_display = wx.TextCtrl(panel, style=display_style); self.ee_qw_display = wx.TextCtrl(panel, style=display_style)
        ee_sizer.Add(wx.StaticText(panel, label="X:"), pos=(1, 0)); ee_sizer.Add(self.ee_x_display, pos=(1, 1), span=(1, 2), flag=wx.EXPAND)
        ee_sizer.Add(wx.StaticText(panel, label="Y:"), pos=(2, 0)); ee_sizer.Add(self.ee_y_display, pos=(2, 1), span=(1, 2), flag=wx.EXPAND)
        ee_sizer.Add(wx.StaticText(panel, label="Z:"), pos=(3, 0)); ee_sizer.Add(self.ee_z_display, pos=(3, 1), span=(1, 2), flag=wx.EXPAND)
        ee_sizer.Add(wx.StaticText(panel, label="Qx:"), pos=(6, 0)); ee_sizer.Add(self.ee_qx_display, pos=(6, 1), span=(1, 2), flag=wx.EXPAND)
        ee_sizer.Add(wx.StaticText(panel, label="Qy:"), pos=(7, 0)); ee_sizer.Add(self.ee_qy_display, pos=(7, 1), span=(1, 2), flag=wx.EXPAND)
        ee_sizer.Add(wx.StaticText(panel, label="Qz:"), pos=(8, 0)); ee_sizer.Add(self.ee_qz_display, pos=(8, 1), span=(1, 2), flag=wx.EXPAND)
        ee_sizer.Add(wx.StaticText(panel, label="Qw:"), pos=(9, 0)); ee_sizer.Add(self.ee_qw_display, pos=(9, 1), span=(1, 2), flag=wx.EXPAND)
        section_sizer.Add(ee_sizer, 0, wx.EXPAND | wx.LEFT | wx.RIGHT, 10)
        main_sizer.Add(section_sizer, 1, wx.EXPAND | wx.ALL, 5)

    def create_input(self, panel, sizer, label_text, default_value, row):
        label = wx.StaticText(panel, label=label_text)
        sizer.Add(label, pos=(row, 0), flag=wx.LEFT | wx.ALIGN_CENTER_VERTICAL, border=10)
        text_ctrl = wx.TextCtrl(panel, value=default_value)
        sizer.Add(text_ctrl, pos=(row, 1), span=(1, 2), flag=wx.EXPAND | wx.RIGHT, border=10)
        return text_ctrl

    # --- Event Handlers ---
    def OnAddToPath(self, event):
        try:
            x, y, z = float(self.x_ctrl.GetValue()), float(self.y_ctrl.GetValue()), float(self.z_ctrl.GetValue())
            qx, qy, qz, qw = float(self.qx_ctrl.GetValue()), float(self.qy_ctrl.GetValue()), float(self.qz_ctrl.GetValue()), float(self.qw_ctrl.GetValue())
            frame_id = self.ros_node.base_frame if self.goal_frame_selection.GetSelection() == 0 else 'world'
            self.path_points.append({'x': x, 'y': y, 'z': z, 'qx': qx, 'qy': qy, 'qz': qz, 'qw': qw, 'frame': frame_id})
            self.path_listbox.Append(f"P{len(self.path_points)}: ({x}, {y}, {z})")
        except ValueError: wx.MessageBox("Invalid input.")

    def OnClearPath(self, event):
        self.path_points = []; self.path_listbox.Clear()

    def OnPublishPath(self, event):
        if self.path_points: self.ros_node.publish_path_point(self.path_points)

    def OnPublish(self, event):
        try:
            frame_id = self.ros_node.base_frame if self.goal_frame_selection.GetSelection() == 0 else 'world'
            self.ros_node.publish_goal(float(self.x_ctrl.GetValue()), float(self.y_ctrl.GetValue()), float(self.z_ctrl.GetValue()),
                                      float(self.qx_ctrl.GetValue()), float(self.qy_ctrl.GetValue()), float(self.qz_ctrl.GetValue()), float(self.qw_ctrl.GetValue()), frame_id)
        except Exception as e: wx.MessageBox(str(e))
    
    def OnHome(self, event):
        self.ros_node.publish_joint(0, 60, 111, 0, 39, 179.9)

    def OnPublishStaticTF(self, event):
        try:
            self.ros_node.publish_static_tf(float(self.tf_x_ctrl.GetValue()), float(self.tf_y_ctrl.GetValue()), float(self.tf_z_ctrl.GetValue()),
                                          float(self.tf_qx_ctrl.GetValue()), float(self.tf_qy_ctrl.GetValue()), float(self.tf_qz_ctrl.GetValue()), float(self.tf_qw_ctrl.GetValue()))
        except Exception as e: wx.MessageBox(str(e))

    def OnEEFrameSelectionChange(self, event):
        self.ros_node.current_ee_display_frame = self.display_frame_map[self.ee_frame_selection.GetSelection()]

    def update_ee_display(self, x, y, z, qx, qy, qz, qw, frame_id):
        wx.CallAfter(self._update_display_safe, x, y, z, qx, qy, qz, qw)

    def _update_display_safe(self, x, y, z, qx, qy, qz, qw):
        self.ee_x_display.SetValue(f"{x:.3f}"); self.ee_y_display.SetValue(f"{y:.3f}"); self.ee_z_display.SetValue(f"{z:.3f}")
        self.ee_qx_display.SetValue(f"{qx:.3f}"); self.ee_qy_display.SetValue(f"{qy:.3f}"); self.ee_qz_display.SetValue(f"{qz:.3f}"); self.ee_qw_display.SetValue(f"{qw:.3f}")

def ros_spin_thread(node):
    rclpy.spin(node)

def main():
    rclpy.init(args=sys.argv)
    ros_node = RobotController()
    executor_thread = threading.Thread(target=ros_spin_thread, args=(ros_node,))
    executor_thread.start()
    app = wx.App(False)
    frame = PublisherFrame(None, "Elfin Hardware Control & Tool", ros_node)
    frame.Show(True)
    app.MainLoop()
    ros_node.destroy_node()
    rclpy.shutdown()
    executor_thread.join()

if __name__ == '__main__':
    main()