"""this is the nonblocking test for the motor. Here we set up the motor task 
then it can be instantiated by the left and right motors"""
from time import ticks_us, ticks_diff, ticks_add
from driver import Motor
from encoder import Encoder
from tshare import Share
from taskcourse import TaskCourse
from math import pi, isfinite, sin, radians
import line_sensor # Only for constant access. Maybe a better solution
from PIDcontroler import PID

SensorData = dict
ManeuverRequest = dict

print("bingus") # ...dont ask...

class TaskManeuver:

    #Task state constants
    S0_IDLE = 0
    S1_PREPARE = 1
    S2_FOLLOW_LINE = 2
    S4_STOP_MOTOR = 4
    S5_BLIND_DRIVE = 5
    S7_POINT_AT_ANGLE = 7

    # Other task constants
    KP: float = 0.001
    KI: float = 0.00
    KD: float = 0
    KM: float = 0.7 # V / (rad/s)
    MAX_TURN_RATIO: float = 0.5 # Max multiplier applied to target speed to stay on line
    MERGE_TURN_RATIO: float = 0.2 # Multiplier applied to target speed when changing lanes]
    HEADING_TOLLERANCE: float = 3.0 #starting tollerance (TUNE)

    LANE_DISTANCE: float = 20.0

    WHEEL_RADIUS = 3.5 #cm
    TRACK_WIDTH = 7.0 #cm
    IR_DISTANCE = 7.0 #cm

    HEADING_KP: float = 0.1 #this is a complete guess rn (TUNE)
    HEADING_KI: float = 0.0 #this is a complete guess rn (TUNE)

    #LINE_POS_KP: float = float(2) # [cm/s / mm]
    #LINE_POS_KI: float = float(0.0) # [cm/s / (mm*s)]
    LINE_VEL_KP: float = float(0.08) # [1/s / mm]
    LINE_VEL_KI: float = float(0.0001) # [1/s / (mm * s)]


    '''1) determining whethere motor driver side is left or right 
    2) Store side as a string on object 
    3) Inititializing timers for motor 
    4) Init motor's timer channels
    5)calling the Motor class for left or right motor '''
    def __init__(self, left_mode : Share, right_mode: Share, left_target: Share, right_target: Share,
                 left_velocity:Share, right_velocity:Share, left_position_cm:Share, right_position_cm:Share,
                 sensor_data: Share, line_follow_flag: Share, lane_change_flag:Share,
                 lane_change_dir:Share, following_target:Share, stop_latch: Share, maneuver_request:Share, maneuver_status: Share, 
                 test_flags=(), period_ms=30):
        #Pull args
        self.left_mode = left_mode
        self.right_mode = right_mode
        self.left_target = left_target
        self.right_target = right_target
        self.left_velocity = left_velocity
        self.right_velocity = right_velocity
        self.left_position_cm = left_position_cm
        self.right_position_cm = right_position_cm
        self.sensor_data: SensorData = sensor_data.value
        self.line_follow_flag = line_follow_flag
        self.lane_change_flag = lane_change_flag
        self.lane_change_dir = lane_change_dir
        self.stop_latch = stop_latch
        self.maneuver_request: ManeuverRequest = maneuver_request.value
        self.maneuver_status = maneuver_status
        self.following_target = following_target
        self.test_flags = test_flags
        if period_ms <= 0:
            raise ValueError("Maneuver period must be positive")
        self.period_ms = period_ms

        # Create line follow PI controller
        #self.line_pos_PI = PID(kp=self.LINE_POS_KP, ki=self.LINE_POS_KI) # Controller to get desired line velocity given position
        self.line_vel_PI = PID(kp=self.LINE_VEL_KP, ki=self.LINE_VEL_KI) # Controller to get desired curve from given line velociy

        # Set starting values
        self.lin_disp_ref = 0.0
        self.rad_disp_ref = 0.0
        self.relative_displacement = 0.0
        self.relative_rotation = 0.0
        self.last_line_position = 0.0
        self.dt = 0 # Time since last run in us
        self.last_run_time = 0

        # Zero displacement values
        self.sensor_data["linear_displacement"] = 0.0
        self.sensor_data["angular_displacement"] = 0.0
        self.state = self.S0_IDLE
        self.active_request_id = -1

    def run(self):
        # Keep the generator alive so the scheduler can run future requests.
        while True:
            # Update task time interval
            self.dt = ticks_diff(ticks_us(), self.last_run_time)
            self.last_run_time = ticks_us()

            if self.stop_latch.value:
                self.set_targets(0.0, 0.0, "stop")
                self.state = self.S0_IDLE
                self.active_request_id = self.maneuver_request["request_id"]

                yield self.state
                continue

            #if lest or right test flag dissable lane change flags
            if any(flag.value for flag in self.test_flags):
                self.line_follow_flag.set(False)
                self.lane_change_flag.set(False)
                self.state = self.S0_IDLE
                yield self.state
                continue

            # Interrupt the current action when a new valid request arrives.
            if ( #if there is a new request return to idle
                self.state != self.S0_IDLE
                and self.maneuver_request["request_id"] >= 0
                and self.maneuver_request["request_id"]
                    != self.active_request_id
            ):
                #self.set_targets(0.0, 0.0, "stop") NOTE: Caused jerk, check this if ghosting occurs
                self.state = self.S0_IDLE

            # Update accumulated displacement using both encoders (this is why this is in manuever)
            if not self.left_position_cm.value == None and not self.right_position_cm.value == None:
                left_disp = self.left_position_cm.value
                right_disp = self.right_position_cm.value
                self.sensor_data["linear_displacement"] = (left_disp + right_disp) / 2
                self.sensor_data["angular_displacement"] = (right_disp - left_disp / 2) / self.TRACK_WIDTH

            # Re-evaluate relative displacements from reference points
            self.relative_displacement = self.sensor_data["linear_displacement"] - self.lin_disp_ref
            self.relative_rotation = self.sensor_data["angular_displacement"] - self.rad_disp_ref

            if self.state == self.S0_IDLE:

                if self.update_requests(): #check if a new request id and updates requests
                    imu = self.sensor_data["imu"]

                    if not self.mode: #no mode set in request
                        self.set_targets(0.0, 0.0, "stop")
                        self.maneuver_status.set({
                            "ID": self.active_request_id,
                            "status": "imu failed"})

                    #go into state based on mode
                    elif self.mode == "line follow":
                        self.last_line_position = None
                        self.last_omega = 0.0
                        self.last_line_delta = 0.0
                        #self.line_pos_PI.reset()
                        self.line_vel_PI.reset()
                        self.state = self.S2_FOLLOW_LINE

                    elif self.mode == "stop":
                        #set left and right target shares for motor task
                        self.state = self.S4_STOP_MOTOR

                    elif self.mode == "blind drive":
                        self.drive_heading = None
                        self.state = self.S5_BLIND_DRIVE


                    elif self.mode == "angle point":
                        self.state = self.S7_POINT_AT_ANGLE

                    else: #unknown mode
                        self.set_targets(0.0, 0.0, "stop")
                        self.maneuver_status.set({
                        "ID": self.active_request_id,
                        "status": "failed",
                    })

                    if self.state != self.S0_IDLE:
                        self.maneuver_status.set({
                            "ID": self.active_request_id,
                            "status": "running",
                        })

            # Apply steering immediately after accepting a line-follow request.
            if self.state == self.S2_FOLLOW_LINE:
                # Line position is in mm; retain the last correction during line loss.
                # But turn off integral control so it doesnt accellerate
                line_position = self.sensor_data["line"]
                on_line = self.sensor_data["line_detected"]

                # If not currently on line, maintain last curvature
                if not on_line:
                    omega = self.last_omega
                    self.last_line_position = None

                else:
                    # If first encounter with line, wait one cycle to mesure line delta
                    if self.last_line_position == None:
                        self.last_line_position = line_position
                        omega = self.last_omega
                    else:
                        if line_position == None: line_position = 0.0 # Fallback if line sensor bugs 

                        # NOTE: Line follow was lobotomized for simplicity/robustness reasons.

                        # Mesure change in line position [mm/us] -> [cm/s]
                        #line_vel = (line_position - self.last_line_position) / self.dt * (1_000_000 / 10)

                        # Evaluate desired line_vel given line_position
                        #line_vel_target = self.line_pos_PI.next_output(0, line_position)

                        # Evaluate omega to achieve target line_vel
                        omega = self.line_vel_PI.next_output(0, line_position)
                        self.last_omega = omega

                # Update motor targets
                self.set_targets_rot(self.starting_speed, omega)

                # Check if target displacement has ellapsed
                # Note: maneuver will not stop by itself, just update maneuver_status
                if self.relative_displacement > self.starting_displacement and self.mode == "line follow":
                    self.maneuver_status.set({
                        "ID": self.active_request_id,
                        "status": "complete"
                    })



            #left and right targets should be 0 for stop
            elif self.state == self.S4_STOP_MOTOR:
                self.set_targets(0.0, 0.0, "stop")
                self.maneuver_status.set({
                        "ID": self.active_request_id,
                        "status": "complete",
                    })
                self.state = self.S0_IDLE


            # Roll forward at set speed. Read encoders to keep orientation constant.
            elif self.state == self.S5_BLIND_DRIVE:
            
                imu = self.sensor_data.get("imu")

                current_heading = imu[0]

                # Capture heading once at the start of this maneuver.
                if self.drive_heading is None:
                    self.drive_heading = current_heading

                heading_error = (
                    (self.drive_heading - current_heading + 180) % 360
                ) - 180

            # Convert heading error to turning rate in rad/s.
                omega = -0.02 * heading_error
                omega = max(-0.5, min(0.5, omega))

                self.set_targets_rot(
                    self.starting_speed,
                    self.starting_omega if self.starting_omega != 0 else omega
                )

                if abs(self.relative_displacement) > abs(self.starting_displacement) and self.mode == "blind drive":
                    self.maneuver_status.set({
                        "ID": self.active_request_id,
                        "status": "complete"
                    })


                
            # Control motors to do an on-the-spot rotation to point ROMI at a given angle. 
            elif self.state == self.S7_POINT_AT_ANGLE: #currently only configures absolute heading
                imu = self.sensor_data["imu"] #fresh imu data
                
                current_heading = imu[0]
                target_heading = self.starting_angle

                #wrap the heading angle
                heading_error = ((target_heading - current_heading + 180) % 360) - 180
                # print("Turn target:", target_heading,
                #     "Current:", current_heading,
                #     "Error:", heading_error)


                if abs(heading_error) <= self.HEADING_TOLLERANCE:
                    self.set_targets(0.0, 0.0, "stop")
                    self.maneuver_status.set({
                        "ID": self.active_request_id,
                        "status": "complete",
                    })
                    self.state = self.S0_IDLE

                else:
                    turn_speed = self.HEADING_KP * (heading_error)
                    max_turn_speed = abs(float(self.starting_speed))

                    if turn_speed > max_turn_speed:
                        turn_speed = max_turn_speed

                    elif turn_speed < -max_turn_speed:
                        turn_speed = -max_turn_speed

                    self.set_targets(turn_speed, -turn_speed)

            yield self.state

    def update_requests(self):
        """displacement, angle, and speed request for current course state"""
        if ( #accept new id
            self.maneuver_request["request_id"] >= 0 
            and self.maneuver_request["request_id"] != self.active_request_id
            ):
            #update request id
            self.active_request_id = self.maneuver_request["request_id"]
            #update request values if new id
            self.starting_displacement = self.maneuver_request["distance"]
            self.starting_angle = self.maneuver_request["angle"] # angle input is degrees
            self.starting_speed = self.maneuver_request["speed"]
            self.starting_omega = self.maneuver_request["omega"]
            self.mode:str = self.maneuver_request["mode"]

            # Set reference displacements to current ASSUMES NEW MANEUVER ALLWAYS RESETS RELATIVE POSITION!!!!!!
            self.lin_disp_ref = self.sensor_data["linear_displacement"]
            self.rad_disp_ref = self.sensor_data["angular_displacement"]

            self.relative_displacement = self.sensor_data["linear_displacement"] - self.lin_disp_ref
            self.relative_rotation = self.sensor_data["angular_displacement"] - self.rad_disp_ref
            return True
        return False


    #function for setting left and right targets value shares for motor task
    def set_targets(self, left, right, mode="rad/s"):
        max_step = 70.0 * self.period_ms / 1000.0

        left_velocity = float(self.left_velocity.value)
        right_velocity = float(self.right_velocity.value)

        left_target = min(
            max(float(left), left_velocity - max_step),
            left_velocity + max_step,
        )
        right_target = min(
            max(float(right), right_velocity - max_step),
            right_velocity + max_step,
        )

        self.left_target.set(left_target)
        self.right_target.set(right_target)
        self.left_mode.set(mode)
        self.right_mode.set(mode)


    def set_targets_rot(self, speed, omega, mode="rad/s"):
        # Convert speed to cm/s for rotation calculation
        speed_cm = speed * self.WHEEL_RADIUS
        
        left_target_cm = speed_cm - (omega * self.TRACK_WIDTH)
        right_target_cm = speed_cm + (omega * self.TRACK_WIDTH)

        # Convert back to rad/s to ensure new set_target behavior is same as old
        left_target_rad = left_target_cm / self.WHEEL_RADIUS
        right_target_rad = right_target_cm / self.WHEEL_RADIUS

        self.set_targets(left_target_rad, right_target_rad, mode)


    # function for setting motor speeds using speed in rad/s and curvature in cm
    #NOTE: Curvature is equal to 1 / radius. Big curvature = tight turn.
    def set_targets_curve(self, speed, curvature, mode="rad/s"):
        # Convert speed to cm/s for calculation
        speed_cm = speed * self.WHEEL_RADIUS

        # v=rw => w=v/r
        omega = speed_cm * curvature

        # Send to lower order motor control
        self.set_targets_rot(speed, omega)

