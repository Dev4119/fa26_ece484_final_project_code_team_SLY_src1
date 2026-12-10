"""One final command outlet. Starts disarmed; hardware defaults to observe-only."""
import json
import math
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from ackermann_msgs.msg import AckermannDrive, AckermannDriveStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from std_srvs.srv import SetBool
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from .control import CommandGate, front_to_steering_wheel


class Adapter(Node):
    def __init__(self, *, mission_adapter=False):
        super().__init__('sly_platform_adapter')
        self.declare_parameter('platform','sim')
        self.declare_parameter('dry_run',True)
        self.declare_parameter('unverified_observe',False)
        self.declare_parameter('hardware_config','')
        self.declare_parameter('adaptive_speed',False)
        self.platform=self.get_parameter('platform').value
        self.dry=self.get_parameter('dry_run').value
        self.modular_stack = mission_adapter and self.declare_parameter('modular_stack', False).value
        if self.modular_stack and self.platform != 'e4':
            raise ValueError('GEM07 modular stack requires platform=e4')
        if mission_adapter:
            self.profile=self.declare_parameter('mission_profile','commissioning').value
            mode=self.declare_parameter('start_mode','wait_lane').value
            if self.profile not in ('commissioning','marked_lap'):
                raise ValueError('Unknown mission profile')
            if self.platform=='sim' and not self.get_parameter('use_sim_time').value:
                raise ValueError('Highbay mission requires use_sim_time=true')
            if self.platform=='e4' and (self.profile!='marked_lap' or mode!='wait_lane' or self.get_parameter('use_sim_time').value):
                raise ValueError('Physical e4 mission requires marked_lap, wait_lane, and vehicle time')
        if self.platform not in ('sim','e4'):raise ValueError('platform must be sim or e4')
        self.operator_input='joy'
        self.keyboard_session=''
        self.key_stamp=-math.inf
        self.request=None;self.received=-math.inf;self.feedback_time=-math.inf
        self.speed=0.;self.override=False;self.report_times={};self.enabled_report=False;self.bus_fault=False
        self.brake=0.;self.gear=0;self.deadman=False;self.joy_time=-math.inf
        self.cfg={};self.pubs={};self.last_tick=None;self.ever_armed=False
        self.e4_state="IDLE";self.phase_at=0.
        self.gate=CommandGate()
        self.adaptive=self.platform=='sim' and self.get_parameter('adaptive_speed').value
        self.terminal_limit=1.
        if self.adaptive:
            from .speed_profile import SmoothSpeed
            from std_msgs.msg import Float64
            self.smoother=SmoothSpeed();self.gate.max_speed=1.
            self.create_subscription(Float64,'/sly/control/terminal_speed_limit',self.on_terminal_limit,5)
        self.status_pub=self.create_publisher(DiagnosticArray,'/sly/control/status',5)
        if not self.modular_stack:
            self.create_subscription(AckermannDriveStamped,'/sly/control/request',self.on_request,5)
        self.create_service(SetBool,'/sly/control/enable',self.on_enable)
        if self.platform=='sim':
            self.create_subscription(Odometry,'/odom',self.on_odom,10)
            if not self.dry:self.pubs['sim']=self.create_publisher(AckermannDrive,'/ackermann_cmd',5)
            self.command_topics=['/ackermann_cmd']
        else:
            from pacmod2_msgs.msg import VehicleSpeedRpt, GlobalRpt, SystemRptFloat, SystemRptInt
            from pacmod2_msgs.msg import GlobalCmd, SystemCmdFloat, SystemCmdInt, PositionWithSpeed
            if self.modular_stack:
                from std_msgs.msg import String
                from pacmod2_msgs.msg import MotorRpt1
                self.startup_pub = self.create_publisher(String, '/sly/control/startup_event', 32)
                self.attempt = 0
                self.start_markers = set()
                self.motor_position = None
                self.motor_received = -math.inf
                self.create_subscription(MotorRpt1, '/pacmod/brake_motor_rpt_1', self.on_brake_motor, 5)
            self.types=(GlobalCmd,SystemCmdFloat,SystemCmdInt,PositionWithSpeed)
            path=self.get_parameter('hardware_config').value
            if path:self.cfg=yaml.safe_load(Path(path).read_text())
            self.gate.max_speed=float(self.cfg.get('max_speed',.2))
            self.gate.max_steering=float(self.cfg.get('max_front_steering',.25))
            if mission_adapter and not self.dry and self.cfg.get('vehicle_id')!='GEM07':
                raise ValueError('Active e4 traffic control requires the GEM07 profile')
            if not self.dry and not self.hardware_ready():
                if not self.get_parameter('unverified_observe').value:
                    raise ValueError('Hardware profile unverified: remain dry_run until direction, speed and braking are tested')
                self.dry=True
                self.get_logger().warning('UNVERIFIED_OBSERVE: hardware profile unverified; no actuator publishers, enable rejected. Restart after verified configuration to use active mode.')
            self.create_subscription(VehicleSpeedRpt,'/pacmod/vehicle_speed_rpt',self.on_speed,10)
            self.create_subscription(GlobalRpt,'/pacmod/global_rpt',self.on_global,10)
            self.create_subscription(SystemRptFloat,'/pacmod/steering_rpt',lambda m:self.report('steering',m),10)
            self.create_subscription(SystemRptFloat,'/pacmod/brake_rpt',lambda m:self.report('brake',m),10)
            self.create_subscription(SystemRptInt,'/pacmod/shift_rpt',lambda m:self.report('gear',m),10)
            if mission_adapter:
                self.operator_input=self.declare_parameter('operator_input','joy').value
                self.keyboard_session=self.declare_parameter('keyboard_session','').value
            if self.operator_input not in ('keyboard','joy','terminal','operator') or (self.operator_input == 'operator' and not self.modular_stack):
                raise ValueError('Unknown operator input')
            if self.operator_input=='keyboard':
                if not self.dry:
                    if not self.keyboard_session:
                        raise ValueError('Keyboard permission requires a session identifier')
                    from std_msgs.msg import Header
                    self.create_subscription(Header,'/sly/operator/key_permission',self.on_key_permission,1)
            elif self.operator_input=='joy' and not (mission_adapter and self.dry):
                self.create_subscription(Joy,'/joy',self.on_joy,10)
            self.command_topics=['/pacmod/global_cmd','/pacmod/accel_cmd','/pacmod/brake_cmd','/pacmod/steering_cmd','/pacmod/shift_cmd']
            if not self.dry:
                for key,typ in [('global',GlobalCmd),('accel',SystemCmdFloat),('brake',SystemCmdFloat),('steering',PositionWithSpeed),('shift',SystemCmdInt)]:
                    self.pubs[key]=self.create_publisher(typ,'/pacmod/'+key+'_cmd',5)
        # On hardware the watchdog does not depend on ROS clock progress.
        clock=Clock(clock_type=ClockType.STEADY_TIME) if self.platform=='e4' else self.get_clock()
        self.create_timer(.05,self.tick,clock=clock)

    def on_terminal_limit(self,m):
        if math.isfinite(m.data) and 0<=m.data<=1:self.terminal_limit=m.data

    def now(self):return self.get_clock().now().nanoseconds/1e9
    def age_clock(self):return time.monotonic() if self.platform=='e4' else self.now()
    def on_brake_motor(self, msg):
        self.motor_received = self.feedback_receipt(msg)
        self.motor_position = float(msg.position) if math.isfinite(msg.position) else None

    def begin_start_attempt(self):
        if self.modular_stack:
            self.attempt += 1
            self.start_markers.clear()
            self.start_marker('OPERATOR_E')

    def start_marker(self, event, **details):
        if not self.modular_stack or not self.attempt or event in self.start_markers:
            return
        from std_msgs.msg import String
        now = self.age_clock()
        def feedback_age(stamp):
            return round(now-stamp, 4) if math.isfinite(stamp) else None
        payload = dict(attempt=self.attempt, event=event, time=self.now(), phase=self.e4_state,
                       enabled=self.enabled_report, gear_feedback=self.gear, brake_feedback=self.brake,
                       vehicle_speed=self.speed if math.isfinite(self.speed) else None,
                       speed_age_s=feedback_age(self.feedback_time),
                       feedback_age_s={key: feedback_age(stamp) for key, stamp in self.report_times.items()},
                       brake_motor_position_rad=self.motor_position,
                       brake_motor_age_s=feedback_age(self.motor_received), **details)
        if details.get('reason') == 'COMPETING_PUBLISHER':
            own = 0 if self.dry else 1
            conflicts = {}
            for topic in self.command_topics:
                endpoints = self.get_publishers_info_by_topic(topic)
                if len(endpoints) > own:
                    conflicts[topic] = [e.node_namespace.rstrip('/')+'/'+e.node_name for e in endpoints]
            payload['publishers'] = conflicts
        self.start_markers.add(event)
        self.startup_pub.publish(String(data=json.dumps(payload, allow_nan=False)))

    def hardware_ready(self):
        c=self.cfg
        return bool(c.get('hardware_verified')) and all(isinstance(c.get(k),(int,float)) and math.isfinite(c[k]) and 0<c[k]<=1
            for k in ('stop_brake','shift_brake','max_throttle','speed_kp','max_speed','max_front_steering')) and c['shift_brake']>.5 and c['max_speed']<=.5 and c['max_front_steering']<=math.radians(35)
    def on_request(self,m):
        self.request=(m.header.stamp.sec+m.header.stamp.nanosec/1e9,m.drive.speed,m.drive.steering_angle)
        self.received=self.age_clock()
        # Remember even a single stop request between timer ticks. A later
        # valid frame must not erase the stop before the command gate sees it.
        if self.gate.enabled and m.drive.speed <= 0.:
            self.gate.disarm('STOP_REQUEST')
    def on_odom(self,m):
        self.speed=float(m.twist.twist.linear.x);self.feedback_time=self.age_clock()
    def feedback_receipt(self,m):
        stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9
        age=self.now()-stamp
        return self.age_clock()-age if 0<=age<=.5 else -math.inf
    def on_speed(self,m):
        self.speed=float(m.vehicle_speed)
        self.feedback_time=self.feedback_receipt(m) if m.vehicle_speed_valid and math.isfinite(self.speed) else -math.inf
        if (self.modular_stack and self.feedback_time != -math.inf and self.gate.enabled
                and 'THROTTLE_PUBLISHED' in self.start_markers and abs(self.speed) > 0.):
            self.start_marker('NONZERO_SPEED_FEEDBACK')
    def on_global(self,m):
        self.override=bool(m.override_active);self.enabled_report=bool(m.enabled)
        self.bus_fault=any(getattr(m,k) for k in ('veh_can_timeout','str_can_timeout','brk_can_timeout','usr_can_timeout','user_can_read_errors'))
        self.report_times['global']=self.feedback_receipt(m)
    def report(self,key,m):
        if not math.isfinite(m.output):
            self.report_times[key] = -math.inf
            return
        self.report_times[key]=self.feedback_receipt(m)
        if key=='brake':self.brake=float(m.output)
        if key=='gear':self.gear=int(m.output)
    def on_joy(self,m):
        button=int(self.cfg.get('deadman_button',4))
        self.deadman=0<=button<len(m.buttons) and bool(m.buttons[button]);self.joy_time=self.age_clock()
    def on_key_permission(self,msg):
        session,_,state=msg.frame_id.partition('/')
        if session!=self.keyboard_session:
            return
        stamp=msg.stamp.sec+msg.stamp.nanosec*1e-9
        if stamp<=self.key_stamp or not 0<=self.now()-stamp<=.35:
            return
        # Never let a late key event revive an already-expired, armed lease.
        expired=self.gate.enabled and not self.permission_held()
        self.key_stamp=stamp
        self.joy_time=self.age_clock()
        self.deadman=state=='held'
        if self.gate.enabled and (not self.deadman or expired):
            self.mission.stop('KEYBOARD_PERMISSION_LOST')

    def permission_held(self):
        age=self.age_clock()-self.joy_time
        if self.operator_input=='keyboard':
            return (self.deadman and 0<=age<=.35 and 0<=self.now()-self.key_stamp<=.35
                    and self.count_publishers('/sly/operator/key_permission')==1)
        return self.deadman and 0<=age<=.5

    def competing(self):
        own=0 if self.dry else 1
        return any(self.count_publishers(t)>own for t in self.command_topics)
    def flags(self):
        age=self.age_clock()
        blocked=self.override
        self.hardware_fault=''
        if self.platform=='e4':
            if self.bus_fault:self.hardware_fault='PACMOD_BUS_FAULT'
            elif any(age-self.report_times.get(k,-math.inf)>.5 for k in ('global','steering','brake','gear')):self.hardware_fault='STALE_PACMOD_FEEDBACK'
            elif not self.dry and not self.permission_held():
                self.hardware_fault={'keyboard':'KEYBOARD_PERMISSION_LOST','terminal':'TERMINAL_LOST','operator':'OPERATOR_LOST','joy':'DEADMAN_RELEASED'}[self.operator_input]
        return dict(override=blocked,competing=self.competing())
    def gate_input(self):
        # Check both source timestamp and independent receipt age.
        now=self.now();age=self.age_clock()
        request=self.request
        if age-self.received>.5 or self.hardware_fault:request=None
        feedback=now-(age-self.feedback_time)
        return now,request,feedback,self.speed
    def on_enable(self,req,res):
        if not req.data:
            self.gate.disarm();res.success=True;res.message='Stop latched';return res
        flags=self.flags()
        if self.dry:
            res.success=False;res.message='Observe-only adapter: no actuator publishers';return res
        if self.platform=='e4' and (self.ever_armed or self.enabled_report or self.gear!=2):
            res.success=False;res.message='Require stopped, disabled PACMod in Neutral; finish previous stop first';return res
        ok,reason=self.gate.arm(*self.gate_input(),**flags)
        if ok and self.adaptive:
            self.smoother.reset(self.speed);self.terminal_limit=1.
        if ok and self.platform=='e4':
            self.set_e4_state('ENABLING')
        self.ever_armed |= ok
        res.success=ok;res.message=self.hardware_fault or reason
        return res
    def tick(self):
        flags=self.flags()
        speed,steering=self.gate.step(*self.gate_input(),**flags)
        if self.adaptive:
            now=self.now();dt=.05 if self.last_tick is None else now-self.last_tick;self.last_tick=now
            if self.gate.enabled and 0<dt<=.2:
                speed,acceleration,jerk=self.smoother.step(min(speed,self.terminal_limit),dt)
            else:
                if self.gate.enabled:self.gate.disarm('CONTROL_TIME_DISCONTINUITY');speed=steering=0.
                self.smoother.reset();acceleration=jerk=0.
        # Never publish competing commands, including zero commands, into a
        # joystick/other controller's outlet. Operator takes over in this case.
        if flags['competing']:
            self.ever_armed=False;self.e4_state='RELEASED'
        if not self.dry and not flags['competing']:
            if self.platform=='sim':
                self.pubs['sim'].publish(AckermannDrive(speed=float(speed),steering_angle=float(steering)))
            elif self.ever_armed:
                self.send_e4(speed,steering)
        status=DiagnosticStatus(name='sly/control',hardware_id=self.platform,
            level=DiagnosticStatus.OK if self.gate.enabled else DiagnosticStatus.WARN,
            message=self.hardware_fault or self.gate.reason,
            values=[KeyValue(key='enabled',value=str(self.gate.enabled)),KeyValue(key='dry_run',value=str(self.dry)),
                    KeyValue(key='speed',value=str(speed)),KeyValue(key='steering',value=str(steering)),
                    KeyValue(key='e4_state',value=self.e4_state)])
        if self.platform=='e4':
            age=self.age_clock()-self.joy_time
            permission='INPUT_STALE' if not 0<=age<=.5 else ('HELD' if self.deadman else 'RELEASED')
            status.values.extend([KeyValue(key='operator_permission',value=permission),
                                  KeyValue(key='operator_permission_required',value=str(not self.dry))])
        if self.adaptive:status.values.extend([KeyValue(key='command_acceleration',value=str(acceleration)),KeyValue(key='command_jerk',value=str(jerk))])
        msg=DiagnosticArray(status=[status]);msg.header.stamp=self.get_clock().now().to_msg();self.status_pub.publish(msg)
    def set_e4_state(self,state):
        self.e4_state=state;self.phase_at=self.age_clock()
        if self.modular_stack:
            self.start_marker('PHASE_' + state)

    def global_command(self,enabled):
        GlobalCmd=self.types[0]
        msg=GlobalCmd(enable=enabled,clear_override=False)
        msg.header.stamp=self.get_clock().now().to_msg()
        self.pubs['global'].publish(msg)

    def send_e4(self,speed,steering):
        _,FloatCmd,IntCmd,SteerCmd=self.types
        age=self.age_clock()
        if self.override:
            # Physical takeover has priority; do not brake or shift against it.
            self.global_command(False)
            self.ever_armed=False;self.set_e4_state('RELEASED')
            return
        fresh=lambda key: 0<=age-self.report_times.get(key,-math.inf)<=.5
        stationary=(math.isfinite(self.speed) and abs(self.speed)<.05
                    and 0<=age-self.feedback_time<=.5)
        if self.gate.enabled and self.e4_state=='DRIVING' and (not self.enabled_report or self.gear!=3):
            self.gate.disarm('PACMOD_NOT_READY')
        if self.gate.enabled and self.e4_state in ('ENABLING','BRAKING','SHIFTING') and age-self.phase_at>3.:
            if self.modular_stack:
                missing = {'ENABLING':'enable feedback', 'BRAKING':'stationary with brake feedback > 0.5',
                           'SHIFTING':'forward gear acknowledgement after shift request'}[self.e4_state]
                self.start_marker('SEQUENCE_TIMEOUT', waiting_for=missing)
            self.gate.disarm('PACMOD_SEQUENCE_TIMEOUT')
        if not self.gate.enabled and self.e4_state not in ('STOPPING','NEUTRAL','DISABLING'):
            self.set_e4_state('STOPPING')
        # Do not re-enable a bus which dropped out after driving. Require an
        # operator to secure the vehicle and explicitly restart the sequence.
        if self.e4_state not in ('ENABLING','DISABLING') and fresh('global') and not self.enabled_report:
            self.gate.disarm('PACMOD_DISABLED')
            self.pubs['accel'].publish(FloatCmd(command=0.))
            self.global_command(False)
            self.ever_armed=False;self.set_e4_state('RELEASED')
            return
        state=self.e4_state
        self.global_command(state!='DISABLING')
        throttle=0.;brake=float(self.cfg['shift_brake'])
        if state=='ENABLING':
            if fresh('global') and self.enabled_report:self.set_e4_state('BRAKING')
        elif state=='BRAKING':
            if stationary and fresh('brake') and self.brake>.5 and self.enabled_report:
                self.set_e4_state('SHIFTING')
        elif state=='SHIFTING':
            if stationary and fresh('brake') and self.brake>.5 and self.enabled_report:
                self.pubs['shift'].publish(IntCmd(command=3))
                if fresh('gear') and self.report_times['gear']>=self.phase_at and self.gear==3:
                    self.set_e4_state('DRIVING')
        elif state=='DRIVING':
            throttle=min(self.cfg['max_throttle'],max(0.,self.cfg['speed_kp']*(speed-self.speed))) if speed>0 else 0.
            brake=self.cfg['stop_brake'] if speed<=0 or self.speed>speed+.1 else 0.
            if brake>0:throttle=0.
            if speed>0:
                self.pubs['steering'].publish(SteerCmd(angular_position=front_to_steering_wheel(steering),angular_velocity_limit=1.))
        elif state=='STOPPING':
            brake=self.cfg['stop_brake']
            if stationary:self.set_e4_state('NEUTRAL')
        elif state=='NEUTRAL':
            if stationary and fresh('brake') and self.brake>.5 and fresh('global') and self.enabled_report:
                self.pubs['shift'].publish(IntCmd(command=2))
                if fresh('gear') and self.report_times['gear']>=self.phase_at and self.gear==2:
                    self.set_e4_state('DISABLING')
        elif state=='DISABLING':
            if fresh('global') and self.report_times['global']>=self.phase_at and not self.enabled_report:
                self.ever_armed=False;self.set_e4_state('IDLE')
        self.pubs['accel'].publish(FloatCmd(command=float(throttle)))
        self.pubs['brake'].publish(FloatCmd(command=float(brake)))
        if self.modular_stack and throttle > 0.:
            self.start_marker('THROTTLE_PUBLISHED', throttle=throttle, brake_command=brake,
                              requested_speed_mps=speed)

    def shutdown_e4(self):
        # Best effort for a normal Ctrl+C; process kill/power loss still needs
        # the vehicle's independent manual takeover procedure.
        if self.platform!='e4' or self.dry or not self.ever_armed:return
        self.gate.disarm('SHUTDOWN_STOP')
        deadline=time.monotonic()+5.
        while rclpy.ok() and self.ever_armed and time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.05)
        if self.ever_armed and not self.competing():
            self.get_logger().error('Stop sequence unconfirmed: operator must secure vehicle; disabling is not braking')
            self.ever_armed=False;self.set_e4_state('RELEASED')
            for _ in range(3):
                self.global_command(False)
                rclpy.spin_once(self,timeout_sec=.05)


def main(args=None):
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    node=Adapter()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        # Normal stopping uses /sly/control/enable false while node remains
        # alive; Ctrl+C must not be used as the physical braking procedure.
        node.shutdown_e4()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
