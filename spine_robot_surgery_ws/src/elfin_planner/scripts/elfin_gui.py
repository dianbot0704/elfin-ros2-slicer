#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseArray, TransformStamped, TwistStamped
from sensor_msgs.msg import JointState, Joy
from control_msgs.msg import JointJog
from std_msgs.msg import Bool, Float32, Int8
from std_srvs.srv import SetBool, Trigger
import tf2_geometry_msgs
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster

# PySide6 Imports
from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout, 
                               QHBoxLayout, QGridLayout, QLabel, QLineEdit, 
                               QPushButton, QGroupBox, QRadioButton, 
                               QButtonGroup, QTabWidget, QSlider, QProgressBar, QCheckBox)
from PySide6.QtCore import QThread, Signal, Slot, Qt, QTimer

# --- CONFIGURATION ---
# Joystick Mapping (Standard Xbox/Logitech Layout)
AXIS = {
    'LEFT_STICK_X': 0,
    'LEFT_STICK_Y': 1,
    'LEFT_TRIGGER': 2,
    'RIGHT_STICK_X': 3,
    'RIGHT_STICK_Y': 4,
    'RIGHT_TRIGGER': 5,
    'D_PAD_X': 6,
    'D_PAD_Y': 7
}

BUTTON = {
    'A': 0,
    'B': 1,
    'X': 2,
    'Y': 3,
    'LEFT_BUMPER': 4,
    'RIGHT_BUMPER': 5,
    'SELECT': 6,
    'START': 7,
    'HOME': 8,
    'LEFT_STICK_CLICK': 9,
    'RIGHT_STICK_CLICK': 10
}

JOY_DEADZONE = 0.1

# ---------------------------------------------------------
# 1. THE ROS WORKER THREAD
# ---------------------------------------------------------
class RosWorker(QThread):
    ee_pose_signal = Signal(float, float, float, float, float, float, float)
    service_response_signal = Signal(bool, str)
    servo_state_signal = Signal(bool)
    fault_state_signal = Signal(bool)
    joint_state_signal = Signal(list)
    servo_status_signal = Signal(int)
    joy_signal = Signal(list, list)
    joy_meta_signal = Signal(str, str, float)
    tracking_error_signal = Signal(float, float, float, float)

    def __init__(self):
        super().__init__()
        self.node = None

        self.base_frame = 'elfin_base_link'
        self.ee_frame = 'elfin_end_link'
        self.current_ee_display_frame = self.base_frame
        self.frame_teleop = self.base_frame

        # State Flags
        self.joystick_enabled = False
        self.tracking_enabled = False
        self.cart_teleop_joy = True
        self.joy_scale = 0.4

        # Button States
        self.prev_btn_rb = 0
        self.prev_btn_lb = 0
        self.prev_btn_start = 0
        self.prev_btn_select = 0

        # Tracking Parameters
        self.track_Kp = 10.0
        self.track_max_vel = 0.4
        self.latest_target_pose = None

    def run(self):
        rclpy.init(args=sys.argv)
        self.node = Node('elfin_gui_control')

        # --- Publishers ---
        self.cart_publisher_ = self.node.create_publisher(PoseStamped, '/cart_goal', 10)
        self.jog_twist_pub_ = self.node.create_publisher(TwistStamped, '/servo_node/delta_twist_cmds', 10)
        self.jog_joint_pub_ = self.node.create_publisher(JointJog, '/servo_node/delta_joint_cmds', 10)
        self.joint_publisher_ = self.node.create_publisher(JointState, '/joint_goal', 10)
        self.vel_publisher_ = self.node.create_publisher(Float32, '/vel', 10)

        # --- Service Clients ---
        self.client_map = {
            'enable': self.node.create_client(SetBool, '/enable_robot'),
            'disable': self.node.create_client(SetBool, '/disable_robot'),
            'clear': self.node.create_client(SetBool, '/clear_fault'),
            'home': self.node.create_client(SetBool, '/home_teleop'),
            'stop': self.node.create_client(SetBool, '/stop_teleop'),
            'start_servo': self.node.create_client(Trigger, '/servo_node/start_servo'),
            'stop_servo': self.node.create_client(Trigger, '/servo_node/stop_servo')
        }

        # --- Subscribers ---
        self.node.create_subscription(Bool, '/enable_state', self.cb_enable, 10)
        self.node.create_subscription(Bool, '/fault_state', self.cb_fault, 10)
        self.node.create_subscription(JointState, '/joint_states', self.cb_joint_states, 10)
        self.node.create_subscription(Int8, '/servo_node/status', self.cb_servo_status, 10)
        self.node.create_subscription(Joy, '/joy', self.cb_joy, 10)
        self.node.create_subscription(PoseStamped, '/target_pose', self.cb_target_pose, 10)

        # TF
        self.tf_buffer_ = Buffer()
        self.tf_listener_ = TransformListener(self.tf_buffer_, self.node)
        self.tf_static_broadcaster_ = StaticTransformBroadcaster(self.node)

        # Timers
        self.node.create_timer(0.2, self.periodic_tf_lookup)
        self.node.create_timer(0.02, self.tracking_loop)

        rclpy.spin(self.node)
        self.node.destroy_node()
        rclpy.shutdown()

    # --- Callbacks ---
    def cb_enable(self, msg): self.servo_state_signal.emit(msg.data)
    def cb_fault(self, msg): self.fault_state_signal.emit(msg.data)
    def cb_servo_status(self, msg): self.servo_status_signal.emit(msg.data)

    def cb_target_pose(self, msg):
        self.latest_target_pose = msg

    def cb_joy(self, msg):
        self.joy_signal.emit(list(msg.axes), list(msg.buttons))
        axes = msg.axes
        buttons = msg.buttons

        if not self.joystick_enabled:
            return

        # Set Joy Scale
        # coarse
        if buttons[BUTTON["RIGHT_BUMPER"]] and not self.prev_btn_rb:
            self.joy_scale = min(1.0, self.joy_scale + 0.1)
        if buttons[BUTTON["LEFT_BUMPER"]] and not self.prev_btn_lb: 
            self.joy_scale = max(0.1, self.joy_scale - 0.1)
        # fine
        if axes[AXIS["RIGHT_TRIGGER"]] < -0.5: 
            self.joy_scale = min(1.0, self.joy_scale + 0.01)
        if axes[AXIS["LEFT_TRIGGER"]] < -0.5: 
            self.joy_scale = max(0.1, self.joy_scale - 0.01)

        # Mode Switching Logic 
        if buttons[BUTTON["START"]] - self.prev_btn_start < 0: # Released
            self.cart_teleop_joy = not self.cart_teleop_joy

        # Frame Switching Logic
        if self.cart_teleop_joy:
            if buttons[BUTTON["SELECT"]] - self.prev_btn_select < 0: # Released
                if self.frame_teleop == self.base_frame: 
                    self.frame_teleop = self.ee_frame
                elif self.frame_teleop == self.ee_frame:
                    self.frame_teleop = self.base_frame

        # Emit current state to GUI
        mode_str = "Cartesian" if self.cart_teleop_joy else "Joint"
        self.joy_meta_signal.emit(mode_str, self.frame_teleop, self.joy_scale)

        # Deadzone Helper
        def get_axis(name):
            val = axes[AXIS[name]]
            if abs(val) < JOY_DEADZONE: return 0.0
            return val
        
        if self.cart_teleop_joy:
            # --- Cartesian Mode ---
            twist_msg = TwistStamped()
            twist_msg.header.stamp = self.node.get_clock().now().to_msg()
            twist_msg.header.frame_id = self.frame_teleop

            # Mapping and scaling
            twist_msg.twist.linear.x = -get_axis("LEFT_STICK_X") * self.joy_scale
            twist_msg.twist.linear.y = get_axis("LEFT_STICK_Y") * self.joy_scale
            twist_msg.twist.linear.z = get_axis("RIGHT_STICK_Y") * self.joy_scale

            twist_msg.twist.angular.x = get_axis("D_PAD_X") * self.joy_scale
            twist_msg.twist.angular.y = get_axis("D_PAD_Y") * self.joy_scale
            twist_msg.twist.angular.z = -get_axis("RIGHT_STICK_X") * self.joy_scale

            self.jog_twist_pub_.publish(twist_msg)
        
        else:
            # ---Joint Mode ---
            joint_msg = JointJog()
            joint_msg.header.stamp = self.node.get_clock().now().to_msg()
            joint_msg.header.frame_id = self.base_frame
            joint_msg.joint_names = [f'elfin_joint{i+1}' for i in range(6)]

            joint_msg.velocities = [
                -get_axis("LEFT_STICK_X") * self.joy_scale,
                -get_axis("LEFT_STICK_Y") * self.joy_scale,
                get_axis("RIGHT_STICK_Y") * self.joy_scale,
                -get_axis("RIGHT_STICK_X") * self.joy_scale,
                get_axis("D_PAD_Y") * self.joy_scale,
                get_axis("D_PAD_X") * self.joy_scale
            ]

            self.jog_joint_pub_.publish(joint_msg)

        # Update previous state
        self.prev_btn_rb = buttons[BUTTON["RIGHT_BUMPER"]]
        self.prev_btn_lb = buttons[BUTTON["LEFT_BUMPER"]]
        self.prev_btn_start = buttons[BUTTON["START"]]
        self.prev_btn_select = buttons[BUTTON["SELECT"]]

    def cb_joint_states(self, msg):
        target_joints = ['elfin_joint1', 'elfin_joint2', 'elfin_joint3', 
                         'elfin_joint4', 'elfin_joint5', 'elfin_joint6']
        current_vals = [0.0] * 6
        try:
            for i, target_name in enumerate(target_joints):
                if target_name in msg.name:
                    idx = msg.name.index(target_name)
                    deg = math.degrees(msg.position[idx])
                    current_vals[i] = deg
            self.joint_state_signal.emit(current_vals)
        except Exception: pass

    # --- Periodic ---
    def periodic_tf_lookup(self):
        try:
            t = self.tf_buffer_.lookup_transform(
                self.current_ee_display_frame, self.ee_frame, rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.05))
            p = t.transform.translation; r = t.transform.rotation
            self.ee_pose_signal.emit(p.x, p.y, p.z, r.x, r.y, r.z, r.w)
        except Exception: pass

    # --- TRACKING LOGIC (THE SERVO LOOP) ---
    def tracking_loop(self):
        # DEBUG: Check if we even enter the loop
        if not self.tracking_enabled:
            return
        if self.latest_target_pose is None:
            print("Tracking active, but NO target pose received yet.") # DEBUG
            return

        try:
            # 1. Get Transform from Robot Base to Target Pose 
            # Check the frame_id of the incoming message
            target_frame = self.latest_target_pose.header.frame_id
            
            # Use a slightly longer timeout for robust debugging
            timeout = rclpy.duration.Duration(seconds=0.1)
            
            if not self.tf_buffer_.can_transform(self.base_frame, target_frame, rclpy.time.Time(), timeout):
                print(f"TF Error: Cannot transform from '{target_frame}' to '{self.base_frame}'")
                return

            target_in_base = self.tf_buffer_.transform(self.latest_target_pose, self.base_frame, timeout)
            
            # 2. Get Current EE Pose in Base Frame
            ee_tf = self.tf_buffer_.lookup_transform(self.base_frame, self.ee_frame, rclpy.time.Time())
            
            # 3. Calculate Error Vector (Target - Current)
            err_x = target_in_base.pose.position.x - ee_tf.transform.translation.x
            err_y = target_in_base.pose.position.y - ee_tf.transform.translation.y
            err_z = target_in_base.pose.position.z - ee_tf.transform.translation.z
            
            linear_error = math.sqrt(err_x**2 + err_y**2 + err_z**2)
            self.tracking_error_signal.emit(linear_error * 1000.0, err_x * 1000.0, err_y * 1000.0, err_z * 1000.0) # mm

            # 4. Proportional Control
            vx = err_x * self.track_Kp
            vy = err_y * self.track_Kp
            vz = err_z * self.track_Kp

            # Clamp velocities
            v_mag = math.sqrt(vx**2 + vy**2 + vz**2)
            if v_mag > self.track_max_vel:
                scale = self.track_max_vel / v_mag
                vx *= scale; vy *= scale; vz *= scale

            # 5. Publish Twist
            twist = TwistStamped()
            twist.header.stamp = self.node.get_clock().now().to_msg()
            twist.header.frame_id = self.base_frame
            twist.twist.linear.x = vx
            twist.twist.linear.y = vy
            twist.twist.linear.z = vz
            
            self.jog_twist_pub_.publish(twist)
            # print(f"Publishing twist: {vx:.2f}, {vy:.2f}, {vz:.2f}") # Uncomment to verify publishing

        except Exception as e:
            print(f"CRITICAL TRACKING ERROR: {e}") # <--- THIS IS THE MOST IMPORTANT LINE
            import traceback
            traceback.print_exc()

    # --- Actions ---
    def call_service(self, action_name):
        client = self.client_map.get(action_name)
        if not client: 
            self.service_response_signal.emit(False, f"Client {action_name} not defined")
            return

        if client.wait_for_service(timeout_sec=1.0):
            if client.srv_type == SetBool: req = SetBool.Request(); req.data = True
            elif client.srv_type == Trigger: req = Trigger.Request()
            else: return
            
            future = client.call_async(req)
            future.add_done_callback(lambda f: self.service_response_signal.emit(f.result().success, f.result().message))
        else:
            self.service_response_signal.emit(False, f"Service {action_name} not available")

    def publish_goal(self, pos, orient, frame_id):
        q = np.array(orient)
        norm = np.linalg.norm(q)
        q = q / norm if norm != 0 else [0,0,0,1]
        goal = PoseStamped()
        goal.header.frame_id = frame_id
        goal.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = pos
        goal.pose.orientation.x, goal.pose.orientation.y, goal.pose.orientation.z, goal.pose.orientation.w = q
        self.cart_publisher_.publish(goal)

    def publish_joint_goal(self, degrees_list):
        rads = [math.radians(d) for d in degrees_list]
        msg = JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = [f'elfin_joint{i+1}' for i in range(6)]
        msg.position = rads
        self.joint_publisher_.publish(msg)

    def publish_velocity_scale(self, scale_percent):
        msg = Float32()
        msg.data = float(scale_percent / 100.0)
        self.vel_publisher_.publish(msg)

    def publish_static_tf(self, pos, orient):
        t = TransformStamped()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.header.frame_id = 'world'
        t.child_frame_id = 'elfin_base_link'
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = pos
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = orient
        self.tf_static_broadcaster_.sendTransform(t)

    # --- JOGGING FUNCTIONS ---
    def send_cartesian_jog(self, axis_index, value, frame_id):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        if axis_index == 0: msg.twist.linear.x = value
        elif axis_index == 1: msg.twist.linear.y = value
        elif axis_index == 2: msg.twist.linear.z = value
        elif axis_index == 3: msg.twist.angular.x = value
        elif axis_index == 4: msg.twist.angular.y = value
        elif axis_index == 5: msg.twist.angular.z = value
        self.jog_twist_pub_.publish(msg)

    def send_joint_jog(self, joint_index, value):
        msg = JointJog()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "elfin_base_link"
        msg.joint_names = [f'elfin_joint{joint_index+1}']
        msg.velocities = [value]
        self.jog_joint_pub_.publish(msg)

    def publish_zero_twist(self, frame_id=None):
        # Publish a zero TwistStamped to immediately stop Cartesian velocity commands
        try:
            msg = TwistStamped()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.header.frame_id = frame_id if frame_id is not None else self.base_frame
            # twist defaults to zero
            self.jog_twist_pub_.publish(msg)
        except Exception:
            pass

# ---------------------------------------------------------
# 2. THE GUI (Main Thread)
# ---------------------------------------------------------
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Elfin Control Center")
        self.resize(1200, 800)
        
        self.worker = RosWorker()
        self.worker.start()
        
        self.worker.ee_pose_signal.connect(self.update_ee_display)
        self.worker.service_response_signal.connect(self.update_result_log)
        self.worker.servo_state_signal.connect(self.update_servo_state)
        self.worker.fault_state_signal.connect(self.update_fault_state)
        self.worker.joint_state_signal.connect(self.update_joint_display)
        self.worker.servo_status_signal.connect(self.update_servo_status)
        self.worker.joy_signal.connect(self.update_joy_visuals)
        self.worker.joy_meta_signal.connect(self.update_joy_meta)
        self.worker.tracking_error_signal.connect(self.update_tracking_error) # NEW
        
        self.joint_limits = [(-180, 180), (-135, 135), (-150, 150), (-180, 180), (-147, 147), (-180, 180)]
        self.vel_sliders_ui = []
        self.current_vel_scale = 0.4
        self.servo_active_flag = False
        
        # Jogging (Button) State
        self.jog_timer = QTimer()
        self.jog_timer.setInterval(50)
        self.jog_timer.timeout.connect(self.jog_loop)
        self.active_jog = None

        # Joystick UI References (for cleaner code)
        self.ui_joy_L_x = None; self.ui_joy_L_y = None; self.ui_joy_L_trig = None
        self.ui_joy_R_x = None; self.ui_joy_R_y = None; self.ui_joy_R_trig = None
        self.ui_joy_btns = {} # Map 'A', 'B' etc to checkbox
        self.joy_watchdog = QTimer()
        self.joy_watchdog.setInterval(1000)
        self.joy_watchdog.timeout.connect(self.on_joy_disconnect)

        # Tracking UI Refs
        self.lbl_track_status = None
        self.bar_track_total = None
        self.bar_err_x = None
        self.bar_err_y = None
        self.bar_err_z = None
        self.lbl_track_error = None
        self.btn_start_track = None
        self.btn_stop_track = None
        
        self.setup_ui()

    def setup_ui(self):
        central = QWidget(); self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)

        # --- TOP: Hardware Control ---
        hw_group = QGroupBox("Hardware Control")
        hw_layout = QHBoxLayout()
        buttons = [("SERVO ON", "#63E363", 'enable'), ("SERVO OFF", "#FC657C", 'disable'),
                   ("CLEAR FAULT", None, 'clear'), ("HOME", "#FFD700", 'home'), ("STOP", "#FF4500", 'stop')]
        for label, color, cmd in buttons:
            btn = QPushButton(label)
            if color: btn.setStyleSheet(f"background-color: {color}; font-weight: bold; padding: 10px;")
            else: btn.setStyleSheet("padding: 10px;")
            btn.clicked.connect(lambda _, c=cmd: self.worker.call_service(c))
            hw_layout.addWidget(btn)
        hw_group.setLayout(hw_layout)
        main_layout.addWidget(hw_group)

        # --- MIDDLE: Tabs & Monitor ---
        middle_layout = QHBoxLayout()
        self.tabs = QTabWidget()
        self.tabs.currentChanged.connect(self.on_tab_changed)
        
        self.tabs.addTab(self.create_cartesian_goal_tab(), "Cartesian Goal")
        self.tabs.addTab(self.create_joint_goal_tab(), "Joint Goal")
        self.tabs.addTab(self.create_jogging_tab(), "Jogging")
        self.tabs.addTab(self.create_joystick_tab(), "Joystick")
        self.tabs.addTab(self.create_tracking_tab(), "Tracking")
        self.tabs.addTab(self.create_tf_tab(), "Set Origin")
        
        middle_layout.addWidget(self.tabs, stretch=1)
        middle_layout.addWidget(self.create_monitor_panel(), stretch=1)
        main_layout.addLayout(middle_layout)

        # --- BOTTOM: Log ---
        log_group = QGroupBox("Result Message")
        log_layout = QVBoxLayout()
        self.result_log = QLineEdit(); self.result_log.setReadOnly(True)
        self.result_log.setAlignment(Qt.AlignCenter); self.result_log.setStyleSheet("font-size: 14px; padding: 5px;")
        log_layout.addWidget(self.result_log)
        log_group.setLayout(log_layout)
        main_layout.addWidget(log_group)

    # --- CARTESIAN GOAL TAB ---
    def create_cartesian_goal_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        self.frame_group = QButtonGroup(self)
        self.rb_local = QRadioButton("Local Frame"); self.rb_local.setChecked(True)
        self.rb_global = QRadioButton("Global Frame")
        self.frame_group.addButton(self.rb_local, 0); self.frame_group.addButton(self.rb_global, 1)
        rl = QHBoxLayout(); rl.addWidget(self.rb_local); rl.addWidget(self.rb_global)
        l.addLayout(rl)
        self.inputs = {}
        g = QGridLayout()
        lbs = ["X", "Y", "Z", "Qx", "Qy", "Qz", "Qw"]
        defs = ["0.50", "0.40", "0.30", "0.00", "1.00", "0.00", "0.00"]
        for i, (lb, v) in enumerate(zip(lbs, defs)):
            g.addWidget(QLabel(lb+":"), i, 0)
            self.inputs[lb] = QLineEdit(v)
            g.addWidget(self.inputs[lb], i, 1)
        l.addLayout(g)
        v_w, v_s = self.create_velocity_control(); self.vel_sliders_ui.append(v_s)
        l.addWidget(v_w)
        btn = QPushButton("PUBLISH CARTESIAN GOAL"); btn.setMinimumHeight(40); btn.clicked.connect(self.on_publish_cart)
        l.addWidget(btn); l.addStretch()
        return w

    # --- JOINT GOAL TAB ---
    def create_joint_goal_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        self.joint_sliders = []
        for i in range(6):
            hl = QHBoxLayout(); hl.addWidget(QLabel(f"J{i+1}"))
            mn, mx = self.joint_limits[i]
            s = QSlider(Qt.Horizontal); s.setRange(mn, mx); s.setValue(0)
            lbl = QLabel("0°"); lbl.setFixedWidth(40)
            s.valueChanged.connect(lambda val, lb=lbl: lb.setText(f"{val}°"))
            hl.addWidget(s); hl.addWidget(lbl)
            self.joint_sliders.append(s); l.addLayout(hl)
        v_w, v_s = self.create_velocity_control(); self.vel_sliders_ui.append(v_s)
        l.addWidget(v_w)
        btn = QPushButton("PUBLISH JOINT GOAL"); btn.setMinimumHeight(40); btn.clicked.connect(self.on_publish_joints)
        l.addWidget(btn); l.addStretch()
        return w

    # --- JOGGING TAB ---
    def create_jogging_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        v_w, v_s = self.create_velocity_control(); self.vel_sliders_ui.append(v_s)
        l.addWidget(v_w)

        # Cartesian jog with Frame Selection
        gb_c = QGroupBox("Cartesian Jog"); vl_c = QVBoxLayout(gb_c)

        # Frame Selection
        self.jog_frame_btn_group = QButtonGroup(self)
        r_base = QRadioButton("Base Frame"); r_base.setChecked(True)
        r_ee = QRadioButton("Tool Frame")
        self.jog_frame_btn_group.addButton(r_base, 0)
        self.jog_frame_btn_group.addButton(r_ee, 1)

        frame_lay = QHBoxLayout()
        frame_lay.addWidget(QLabel("Frame:"))
        frame_lay.addWidget(r_base)
        frame_lay.addWidget(r_ee)
        vl_c.addLayout(frame_lay)

        # Button Grid
        gl_c = QGridLayout()
        axes = ["X", "Y", "Z", "Rx", "Ry", "Rz"]
        for i, ax in enumerate(axes):
            btn_n = QPushButton(f"{ax} -"); btn_p = QPushButton(f"{ax} +")
            # Connect
            btn_n.pressed.connect(lambda i=i: self.start_jog('cart', i, -1.0))
            btn_n.released.connect(self.stop_jog)
            btn_p.pressed.connect(lambda i=i: self.start_jog('cart', i, 1.0))
            btn_p.released.connect(self.stop_jog)
            gl_c.addWidget(QLabel(ax), i, 0); gl_c.addWidget(btn_n, i, 1); gl_c.addWidget(btn_p, i, 2)
        vl_c.addLayout(gl_c)
        l.addWidget(gb_c)

        # Joint Jog
        gb_j = QGroupBox("Joint Jog"); gl_j = QGridLayout()
        for i in range(6):
            btn_n = QPushButton(f"J{i+1} -"); btn_p = QPushButton(f"J{i+1} +")
            btn_n.pressed.connect(lambda i=i: self.start_jog('joint', i, -1.0))
            btn_n.released.connect(self.stop_jog)
            btn_p.pressed.connect(lambda i=i: self.start_jog('joint', i, 1.0))
            btn_p.released.connect(self.stop_jog)
            gl_j.addWidget(QLabel(f"J{i+1}"), i, 0); gl_j.addWidget(btn_n, i, 1); gl_j.addWidget(btn_p, i, 2)
        gb_j.setLayout(gl_j); l.addWidget(gb_j)
        l.addStretch()
        return w

    # --- JOYSTICK TAB ---
    def create_joystick_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        
        # 1. Header (Status + Mode)
        head_box = QHBoxLayout()
        self.lbl_joy_connection = QLabel("WAITING...")
        self.lbl_joy_connection.setStyleSheet("background-color: orange; color: black; padding: 5px; font-weight: bold;")
        head_box.addWidget(self.lbl_joy_connection)
        
        self.lbl_joy_mode = QLabel("Mode: Cartesian")
        self.lbl_joy_mode.setStyleSheet("font-size: 14px; font-weight: bold; color: blue;")
        self.lbl_joy_frame = QLabel("Frame: elfin_base_link")
        self.lbl_joy_frame.setStyleSheet("font-size: 14px; font-weight: bold; color: green;")
        head_box.addWidget(self.lbl_joy_mode)
        head_box.addWidget(self.lbl_joy_frame)
        l.addLayout(head_box)

        # 2. Main Controller Dashboard
        dash_group = QGroupBox("Controller Input Monitor"); dash_layout = QHBoxLayout()
        
        # --- Left Panel (L-Stick, D-Pad, L-Shoulders) ---
        left_panel = QVBoxLayout()
        # Shoulders
        lp_shoulders = QHBoxLayout()
        self.ui_joy_btns['LEFT_BUMPER'] = QCheckBox("LB"); self.ui_joy_btns['LEFT_BUMPER'].setEnabled(False)
        self.ui_joy_L_trig = QProgressBar(); self.ui_joy_L_trig.setRange(0, 100); self.ui_joy_L_trig.setFormat("LT")
        lp_shoulders.addWidget(self.ui_joy_btns['LEFT_BUMPER']); lp_shoulders.addWidget(self.ui_joy_L_trig)
        left_panel.addLayout(lp_shoulders)
        # Stick
        left_panel.addWidget(QLabel("Left Stick"))
        self.ui_joy_L_x = QProgressBar(); self.ui_joy_L_x.setRange(-100, 100); self.ui_joy_L_x.setFormat("X: %v")
        self.ui_joy_L_y = QProgressBar(); self.ui_joy_L_y.setRange(-100, 100); self.ui_joy_L_y.setFormat("Y: %v")
        left_panel.addWidget(self.ui_joy_L_x); left_panel.addWidget(self.ui_joy_L_y)
        # D-Pad (as simpler labels or checks)
        left_panel.addWidget(QLabel("D-Pad (Arrows)"))
        dash_layout.addLayout(left_panel)

        # --- Center Panel (System Buttons + Scale) ---
        center_panel = QVBoxLayout()
        center_panel.setAlignment(Qt.AlignTop)
        # Start/Select
        sys_btns = QHBoxLayout()
        for b in ['SELECT', 'HOME', 'START']:
            self.ui_joy_btns[b] = QCheckBox(b); self.ui_joy_btns[b].setEnabled(False)
            sys_btns.addWidget(self.ui_joy_btns[b])
        center_panel.addLayout(sys_btns)
        # Scale
        center_panel.addSpacing(20)
        center_panel.addWidget(QLabel("Speed Scaling"))
        self.joy_scale_bar = QProgressBar(); self.joy_scale_bar.setRange(0, 100); self.joy_scale_bar.setFormat("%v %")
        self.joy_scale_bar.setOrientation(Qt.Vertical); self.joy_scale_bar.setMinimumHeight(150)
        center_row = QHBoxLayout(); center_row.addStretch(); center_row.addWidget(self.joy_scale_bar); center_row.addStretch()
        center_panel.addLayout(center_row)
        dash_layout.addLayout(center_panel)

        # --- Right Panel (R-Stick, ABXY, R-Shoulders) ---
        right_panel = QVBoxLayout()
        # Shoulders
        rp_shoulders = QHBoxLayout()
        self.ui_joy_btns['RIGHT_BUMPER'] = QCheckBox("RB"); self.ui_joy_btns['RIGHT_BUMPER'].setEnabled(False)
        self.ui_joy_R_trig = QProgressBar(); self.ui_joy_R_trig.setRange(0, 100); self.ui_joy_R_trig.setFormat("RT")
        rp_shoulders.addWidget(self.ui_joy_btns['RIGHT_BUMPER']); rp_shoulders.addWidget(self.ui_joy_R_trig)
        right_panel.addLayout(rp_shoulders)
        # Stick
        right_panel.addWidget(QLabel("Right Stick"))
        self.ui_joy_R_x = QProgressBar(); self.ui_joy_R_x.setRange(-100, 100); self.ui_joy_R_x.setFormat("X: %v")
        self.ui_joy_R_y = QProgressBar(); self.ui_joy_R_y.setRange(-100, 100); self.ui_joy_R_y.setFormat("Y: %v")
        right_panel.addWidget(self.ui_joy_R_x); right_panel.addWidget(self.ui_joy_R_y)
        # ABXY
        abxy_grid = QGridLayout()
        for b_name, pos in [('Y', (0,1)), ('X', (1,0)), ('B', (1,2)), ('A', (2,1))]:
            self.ui_joy_btns[b_name] = QCheckBox(b_name); self.ui_joy_btns[b_name].setEnabled(False)
            abxy_grid.addWidget(self.ui_joy_btns[b_name], *pos)
        right_panel.addLayout(abxy_grid)
        dash_layout.addLayout(right_panel)

        dash_group.setLayout(dash_layout)
        l.addWidget(dash_group)
        l.addStretch()
        return w

    # --- POSE TRACKING TAB ---
    def create_tracking_tab(self):
        w = QWidget(); l = QVBoxLayout(w)

        # Header
        header = QLabel("Visual Servoing Dashboard"); header.setAlignment(Qt.AlignCenter)
        header.setStyleSheet("font-size: 18px; font-weight: bold; margin-bottom: 10px;")
        l.addWidget(header)

        # Main Status Indicator
        self.lbl_track_status = QLabel("WAITING FOR TARGET")
        self.lbl_track_status.setAlignment(Qt.AlignCenter)
        self.lbl_track_status.setStyleSheet("background-color: gray; color: white; font-weight: bold; font-size: 20px; padding: 15px; border-radius: 5px;")
        l.addWidget(self.lbl_track_status)

        # Detailed Error Bars (Grouped)
        g_err = QGroupBox("Positional Error (mm)"); l_err = QGridLayout()

        # Total Error
        self.bar_track_total = QProgressBar()
        self.bar_track_total.setRange(0, 500); self.bar_track_total.setFormat("Total: %v mm")
        self.bar_track_total.setStyleSheet("QProgressBar::chunk { background-color: #ff5555; } height: 25px;")
        l_err.addWidget(QLabel("Distance:"), 0, 0); l_err.addWidget(self.bar_track_total, 0, 1)

        # XYZ Components (Centered at 0)
        self.bar_err_x = self.create_centered_bar("X"); self.bar_err_y = self.create_centered_bar("Y"); self.bar_err_z = self.create_centered_bar("Z")
        l_err.addWidget(QLabel("X Axis:"), 1, 0); l_err.addWidget(self.bar_err_x, 1, 1)
        l_err.addWidget(QLabel("Y Axis:"), 2, 0); l_err.addWidget(self.bar_err_y, 2, 1)
        l_err.addWidget(QLabel("Z Axis:"), 3, 0); l_err.addWidget(self.bar_err_z, 3, 1)
        
        g_err.setLayout(l_err); l.addWidget(g_err)

        # Tuning Controls
        g_tune = QGroupBox("Live Tuning"); l_tune = QHBoxLayout()
        
        # Gain Slider
        l_tune.addWidget(QLabel("Gain (Kp):"))
        s_kp = QSlider(Qt.Horizontal); s_kp.setRange(1, 100); s_kp.setValue(20) # 0.1 to 10.0
        lbl_kp = QLabel("2.0"); lbl_kp.setFixedWidth(30)
        s_kp.valueChanged.connect(lambda v: self.update_tuning(v, s_vel.value(), lbl_kp, lbl_vel))
        l_tune.addWidget(s_kp); l_tune.addWidget(lbl_kp)
        
        l_tune.addSpacing(20)

        # Max Vel Slider
        l_tune.addWidget(QLabel("Max Vel (m/s):"))
        s_vel = QSlider(Qt.Horizontal); s_vel.setRange(1, 100); s_vel.setValue(40) # 0.01 to 1.0
        lbl_vel = QLabel("0.4"); lbl_vel.setFixedWidth(30)
        s_vel.valueChanged.connect(lambda v: self.update_tuning(s_kp.value(), v, lbl_kp, lbl_vel))
        l_tune.addWidget(s_vel); l_tune.addWidget(lbl_vel)
        g_tune.setLayout(l_tune); l.addWidget(g_tune)

        # Start/Stop Tracking Buttons
        btn_row = QHBoxLayout()
        self.btn_start_track = QPushButton("START TRACKING")
        self.btn_start_track.setStyleSheet("background-color: #63E363; font-weight: bold; padding: 8px;")
        self.btn_stop_track = QPushButton("STOP TRACKING")
        self.btn_stop_track.setStyleSheet("background-color: #FC657C; font-weight: bold; padding: 8px;")
        self.btn_stop_track.setEnabled(False)
        self.btn_start_track.clicked.connect(self.start_tracking)
        self.btn_stop_track.clicked.connect(self.stop_tracking)
        btn_row.addStretch(); btn_row.addWidget(self.btn_start_track); btn_row.addWidget(self.btn_stop_track); btn_row.addStretch()
        l.addLayout(btn_row)
        l.addStretch()
        return w
    
    # --- SET ORIGIN TAB ---
    def create_tf_tab(self):
        w = QWidget(); l = QVBoxLayout(w)
        self.tf_inputs = {}
        g = QGridLayout()
        lbs = ["X", "Y", "Z", "Qx", "Qy", "Qz", "Qw"]
        defs = ["0.00", "1.00", "0.00", "0.00", "0.00", "0.00", "1.00"]
        for i, (lb, v) in enumerate(zip(lbs, defs)):
            g.addWidget(QLabel(lb+":"), i, 0)
            self.tf_inputs[lb] = QLineEdit(v)
            g.addWidget(self.tf_inputs[lb], i, 1)
        l.addLayout(g)
        btn = QPushButton("PUBLISH TF"); btn.setMinimumHeight(40)
        btn.clicked.connect(self.on_publish_tf)
        l.addWidget(btn); l.addStretch()
        return w

    # --- MONITOR PANEL ---
    def create_monitor_panel(self):
        w = QWidget(); l = QVBoxLayout(w); l.setContentsMargins(0,0,0,0)
        gb_s = QGroupBox("Robot Status"); gl_s = QGridLayout()
        self.lbl_servo = QLineEdit("Unknown"); self.lbl_servo.setReadOnly(True); self.lbl_servo.setAlignment(Qt.AlignCenter)
        self.lbl_fault = QLineEdit("Unknown"); self.lbl_fault.setReadOnly(True); self.lbl_fault.setAlignment(Qt.AlignCenter)
        gl_s.addWidget(QLabel("Servo State:"), 0, 0); gl_s.addWidget(self.lbl_servo, 0, 1)
        gl_s.addWidget(QLabel("Fault State:"), 1, 0); gl_s.addWidget(self.lbl_fault, 1, 1)
        self.lbl_moveit_status = QLineEdit("Code: -"); self.lbl_moveit_status.setReadOnly(True)
        gl_s.addWidget(QLabel("MoveIt Status:"), 2, 0); gl_s.addWidget(self.lbl_moveit_status, 2, 1)
        gb_s.setLayout(gl_s); l.addWidget(gb_s)
        
        hl = QHBoxLayout()
        gb_e = QGroupBox("End-Effector Pose"); vl_e = QVBoxLayout()
        self.ee_grp = QButtonGroup(self)
        r1 = QRadioButton("Robot"); r1.setChecked(True); r2 = QRadioButton("World")
        self.ee_grp.addButton(r1, 0); self.ee_grp.addButton(r2, 1)
        self.ee_grp.idClicked.connect(lambda id: setattr(self.worker, 'current_ee_display_frame', self.worker.base_frame if id==0 else 'world'))
        rh = QHBoxLayout(); rh.addWidget(r1); rh.addWidget(r2); vl_e.addLayout(rh)
        self.ee_disp = {}
        ge = QGridLayout()
        lbs = ["X", "Y", "Z", "Qx", "Qy", "Qz", "Qw"]
        for i, lb in enumerate(lbs):
            ge.addWidget(QLabel(lb+":"), i, 0)
            self.ee_disp[lb] = QLineEdit(); self.ee_disp[lb].setReadOnly(True)
            ge.addWidget(self.ee_disp[lb], i, 1)
        vl_e.addLayout(ge); gb_e.setLayout(vl_e)
        gb_j = QGroupBox("Joint State (deg)"); vl_j = QVBoxLayout(); gj = QGridLayout()
        self.j_disp_widgets = []
        for i in range(6):
            gj.addWidget(QLabel(f"J{i+1}:"), i, 0)
            le = QLineEdit("0.00"); le.setReadOnly(True)
            self.j_disp_widgets.append(le)
            gj.addWidget(le, i, 1)
        vl_j.addLayout(gj); vl_j.addStretch(); gb_j.setLayout(vl_j)
        hl.addWidget(gb_e); hl.addWidget(gb_j)
        l.addLayout(hl)
        return w

    # --- HELPERS ---
    # Velocity Slider
    def create_velocity_control(self):
        c = QWidget(); h = QHBoxLayout(c); h.setContentsMargins(0, 5, 0, 5)
        s = QSlider(Qt.Horizontal); s.setRange(1, 100); s.setValue(40)
        l = QLabel("40%"); l.setFixedWidth(40)
        s.valueChanged.connect(lambda v: l.setText(f"{v}%"))
        s.valueChanged.connect(self.sync_velocity_sliders)
        h.addWidget(QLabel("Velocity Scale:")); h.addWidget(s); h.addWidget(l)
        return c, s

    def sync_velocity_sliders(self, value):
        self.current_vel_scale = float(value) / 100.0
        for s in self.vel_sliders_ui:
            if s.value() != value:
                s.blockSignals(True); s.setValue(value); s.blockSignals(False)
        self.worker.publish_velocity_scale(value)

    # Center Bar
    def create_centered_bar(self, label):
        b = QProgressBar(); b.setRange(0, 200); b.setValue(100); b.setFormat(f"{label}: %v mm")
        # Visual trick: 100 is "0 error". <100 is neg, >100 is pos. We will handle logic in update.
        b.setTextVisible(True)
        return b

    def update_tuning(self, val_kp, val_vel, lbl_kp, lbl_vel):
        kp = val_kp / 10.0
        vel = val_vel / 100.0
        lbl_kp.setText(str(kp)); lbl_vel.setText(str(vel))
        self.worker.track_Kp = kp
        self.worker.track_max_vel = vel

    # --- ACTIONS ---
    def start_jog(self, jtype, axis, direction):
        # Determine Frame based on GUI Radio Button
        frame = self.worker.base_frame
        if jtype == 'cart' and self.jog_frame_btn_group.checkedId() == 1:
            frame = self.worker.ee_frame
        
        self.active_jog = (jtype, axis, direction, frame)
        self.jog_timer.start()

    def stop_jog(self):
        self.jog_timer.stop()
        if self.active_jog:
            jtype, axis, _, frame = self.active_jog
            if jtype == 'cart': 
                self.worker.send_cartesian_jog(axis, 0.0, frame)
            else: 
                self.worker.send_joint_jog(axis, 0.0)
        self.active_jog = None

    def jog_loop(self):
        if not self.active_jog: return
        jtype, axis, direction, frame = self.active_jog
        scaled_val = direction * self.current_vel_scale

        if jtype == 'cart': 
            self.worker.send_cartesian_jog(axis, scaled_val, frame)
        else: 
            self.worker.send_joint_jog(axis, scaled_val)

    def on_publish_cart(self):
        try: vals = [float(self.inputs[k].text()) for k in ["X","Y","Z","Qx","Qy","Qz","Qw"]]
        except: return
        f = self.worker.base_frame if self.frame_group.checkedId() == 0 else 'world'
        self.worker.publish_goal(vals[:3], vals[3:], f)

    def on_publish_joints(self):
        self.worker.publish_joint_goal([s.value() for s in self.joint_sliders])

    def on_publish_tf(self):
        try: vals = [float(self.tf_inputs[k].text()) for k in ["X","Y","Z","Qx","Qy","Qz","Qw"]]
        except: return
        self.worker.publish_static_tf(vals[:3], vals[3:])

    # --- TRACKING CONTROL ACTIONS ---
    def start_tracking(self):
        self.worker.tracking_enabled = True
        self.btn_start_track.setEnabled(False)
        self.btn_stop_track.setEnabled(True)
        self.lbl_track_status.setText("TRACKING (STARTED)")
        self.lbl_track_status.setStyleSheet("background-color: #FFAA00; color: black; font-weight: bold; font-size: 20px; padding: 15px; border-radius: 5px;")

    def stop_tracking(self):
        self.worker.tracking_enabled = False
        # Publish zero velocities to ensure the robot stops
        try:
            self.worker.publish_zero_twist()
        except Exception:
            pass
        self.btn_start_track.setEnabled(True)
        self.btn_stop_track.setEnabled(False)
        self.lbl_track_status.setText("STOPPED")
        self.lbl_track_status.setStyleSheet("background-color: gray; color: white; font-weight: bold; font-size: 20px; padding: 15px; border-radius: 5px;")

    # --- TAB LOGIC ---
    @Slot(int)
    def on_tab_changed(self, index):
        SERVO_MODES = [2, 3, 4] # Jogging Buttons or Joystick
        TRACKING_TAB = 4
        JOYSTICK_TAB = 3

        # 1. Servo Management
        if index in SERVO_MODES:
            if not self.servo_active_flag:
                self.worker.call_service('start_servo')
                self.servo_active_flag = True
                self.update_result_log(True, "Switching to Servo Mode...")
        else:
            if self.servo_active_flag:
                self.worker.call_service('stop_servo')
                self.servo_active_flag = False
                self.update_result_log(True, "Stopping Servo Mode...")

        # 2. Enable/Disable Joystick Publishing Logic
        self.worker.joystick_enabled = (index == JOYSTICK_TAB)
        # NOTE: Do NOT auto-enable tracking when switching to the Tracking tab.
        # Tracking will be started/stopped explicitly by the user via the UI buttons.

    # --- UPDATES ---
    @Slot(float, float, float, float, float, float, float)
    def update_ee_display(self, x, y, z, qx, qy, qz, qw):
        v = [x, y, z, qx, qy, qz, qw]
        for k, val in zip(["X","Y","Z","Qx","Qy","Qz","Qw"], v): self.ee_disp[k].setText(f"{val:.3f}")

    @Slot(list)
    def update_joint_display(self, vals):
        for i, val in enumerate(vals): self.j_disp_widgets[i].setText(f"{val:.1f}")

    @Slot(bool, str)
    def update_result_log(self, s, m):
        self.result_log.setText(m)
        self.result_log.setStyleSheet(f"background-color: {'#C8E1C8' if s else '#E1C8C8'};")

    @Slot(bool)
    def update_servo_state(self, e):
        self.lbl_servo.setText("ENABLED" if e else "DISABLED")
        self.lbl_servo.setStyleSheet(f"background-color: {'#90EE90' if e else '#FFB6C1'}; font-weight: bold;")

    @Slot(bool)
    def update_fault_state(self, f):
        self.lbl_fault.setText("FAULT" if f else "NO FAULT")
        self.lbl_fault.setStyleSheet(f"background-color: {'#FF4500' if f else '#90EE90'}; font-weight: bold;")

    @Slot(int)
    def update_servo_status(self, code):
        text = {0: 'Ready', 1: 'No Warning', 2: 'Collision!', 3: 'Collision!', 4: 'Singularity'}.get(code, f"Code: {code}")
        self.lbl_moveit_status.setText(text)
        if code == 0: self.lbl_moveit_status.setStyleSheet("background-color: #90EE90; color: black;")
        elif code in [1, 3]: self.lbl_moveit_status.setStyleSheet("background-color: #FFD700; color: black;")
        else: self.lbl_moveit_status.setStyleSheet("background-color: #FF4500; color: white")

    @Slot(list, list)
    def update_joy_visuals(self, axes, buttons):
        self.lbl_joy_connection.setText("CONNECTED")
        self.lbl_joy_connection.setStyleSheet("background-color: #90EE90; color: black; padding: 5px; font-weight: bold;")
        self.joy_watchdog.start(1000)

        # Map Axes (Assuming standard mapping)
        def to_pct(val): return int(val * 100)
        # Sticks
        if len(axes) > AXIS['LEFT_STICK_Y']:
            self.ui_joy_L_x.setValue(to_pct(axes[AXIS['LEFT_STICK_X']]))
            self.ui_joy_L_y.setValue(to_pct(axes[AXIS['LEFT_STICK_Y']]))
        if len(axes) > AXIS['RIGHT_STICK_Y']:
            self.ui_joy_R_x.setValue(to_pct(axes[AXIS['RIGHT_STICK_X']]))
            self.ui_joy_R_y.setValue(to_pct(axes[AXIS['RIGHT_STICK_Y']]))
        # Triggers (Convert -1..1 to 0..100 roughly)
        if len(axes) > AXIS['RIGHT_TRIGGER']:
            # Triggers often sit at 1.0 (unpressed) to -1.0 (pressed) or 0 to -1. Depends on driver.
            # Assuming standard ROS joy: 1.0 (unpressed) -> -1.0 (pressed). 
            # Let's just show absolute val or inverted.
            # Simple visual: just show the raw val mapping to bar
            self.ui_joy_L_trig.setValue(abs(to_pct(axes[AXIS['LEFT_TRIGGER']]))) 
            self.ui_joy_R_trig.setValue(abs(to_pct(axes[AXIS['RIGHT_TRIGGER']])))

        # Map Buttons
        for name, idx in BUTTON.items():
            if name in self.ui_joy_btns and idx < len(buttons):
                self.ui_joy_btns[name].setChecked(bool(buttons[idx]))

    @Slot(str, str, float)
    def update_joy_meta(self, mode, frame, scale):
        self.lbl_joy_mode.setText(f"Mode: {mode}")
        if frame == "elfin_base_link":
            frame_text = "Base"
        elif frame == "elfin_end_link":
            frame_text = "Tool"
        else:
            frame_text = frame
        self.lbl_joy_frame.setText(f"Frame: {frame_text}")
        self.joy_scale_bar.setValue(int(scale * 100))

    @Slot()
    def on_joy_disconnect(self):
        self.lbl_joy_connection.setText("NO SIGNAL / DISCONNECTED")
        self.lbl_joy_connection.setStyleSheet("background-color: #FFB6C1; color: black; padding: 5px; font-weight: bold;")
        # Zero out bars
        self.ui_joy_L_x.setValue(0); self.ui_joy_L_y.setValue(0)
        self.ui_joy_R_x.setValue(0); self.ui_joy_R_y.setValue(0)

    @Slot(float, float, float, float)
    def update_tracking_error(self, total, x, y, z):
        # Update Total
        self.bar_track_total.setValue(int(total))
        self.bar_track_total.setFormat(f"Total: {total:.1f} mm")

        # Status Logic
        if total < 2.0:
            self.lbl_track_status.setText("LOCKED"); self.lbl_track_status.setStyleSheet("background-color: #00AA00; color: white; font-weight: bold; font-size: 20px; padding: 15px; border-radius: 5px;")
            self.bar_track_total.setStyleSheet("QProgressBar::chunk { background-color: #00AA00; }")
        elif total < 50.0:
            self.lbl_track_status.setText("TRACKING..."); self.lbl_track_status.setStyleSheet("background-color: #FFAA00; color: black; font-weight: bold; font-size: 20px; padding: 15px; border-radius: 5px;")
            self.bar_track_total.setStyleSheet("QProgressBar::chunk { background-color: #FFAA00; }")
        else:
            self.lbl_track_status.setText("ACQUIRING / FAR"); self.lbl_track_status.setStyleSheet("background-color: #FF4444; color: white; font-weight: bold; font-size: 20px; padding: 15px; border-radius: 5px;")
            self.bar_track_total.setStyleSheet("QProgressBar::chunk { background-color: #FF4444; }")

        # Update XYZ (Shifted by 100 for centering display)
        # Range is 0-200. 100 is 0. 
        # Clamp visual range to +/- 100mm
        def set_center_bar(bar, val):
            clamped = max(-100, min(100, val))
            bar.setValue(int(clamped + 100))
            bar.setFormat(f"{val:.1f} mm")
            # Dynamic Color? Maybe too distracting. Keep standard blue/green.
        
        set_center_bar(self.bar_err_x, x)
        set_center_bar(self.bar_err_y, y)
        set_center_bar(self.bar_err_z, z)
        
    def closeEvent(self, event):
        self.worker.quit(); event.accept()

if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())