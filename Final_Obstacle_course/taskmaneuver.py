"""this is the nonblocking test for the motor. Here we set up the motor task 
then it can be instantiated by the left and right motors"""
from time import ticks_us, ticks_diff, ticks_add
from driver import Motor
from encoder import Encoder
from tshare import Share
from taskcourse import TaskCourse
from math import pi, isfinite, sin, radians
import line_sensor # Only for constant access. Maybe a better solution

print("bingus") # ...dont ask...

class TaskManeuver:

    #Task state constants
    S0_IDLE = 0
    S1_PREPARE = 1
    S2_FOLLOW_LINE = 2
    S3_MERGE_LANE = 3
    S4_STOP_MOTOR = 4
    S5_BLIND_DRIVE_F = 5
    S6_BLIND_DRIVE_R = 6
    S7_POINT_AT_ANGLE = 7

    # Other task constants
    KP: float = 0.001
    KI: float = 0.00
    KD: float = 0
    KM: float = 0.7 # V / (rad/s)
    MAX_TURN_RATIO: float = 0.5 # Max multiplier applied to target speed to stay on line
    MERGE_TURN_RATIO: float = 0.2 # Multiplier applied to target speed when changing lanes]
    HEADING_TOLLERANCE: float = 3.0 #starting tollerance (TUNE)
    HEADING_KP: float = 0.1 #this is a complete guess rn (TUNE)
    LANE_DISTANCE: float = 20.0

    WHEEL_RADIUS = 3.5 #cm
    TRACK_WIDTH = 7.0 #cm


    '''1) determining whethere motor driver side is left or right 
    2) Store side as a string on object 
    3) Inititializing timers for motor 
    4) Init motor's timer channels
    5)calling the Motor class for left or right motor '''
    def __init__(self, left_mode : Share, right_mode: Share, left_target: Share, right_target: Share,
                 left_velocity:Share, right_velocity:Share, left_position_cm:Share, right_position_cm:Share,
                 sensor_data: Share, line_follow_flag: Share, lane_change_flag:Share,
                 lane_change_dir:Share, following_target:Share, maneuver_request:Share, maneuver_status: Share, 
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
        self.sensor_data = sensor_data
        self.line_follow_flag = line_follow_flag
        self.lane_change_flag = lane_change_flag
        self.lane_change_dir = lane_change_dir
        self.maneuver_request = maneuver_request
        self.maneuver_status = maneuver_status
        self.following_target = following_target
        self.test_flags = test_flags
        if period_ms <= 0:
            raise ValueError("Maneuver period must be positive")
        self.period_ms = period_ms
        # Set starting values
        self.state = self.S0_IDLE
        self.active_request_id = -1

    def run(self):
        # Keep the generator alive so the scheduler can run future requests.
        while True:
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
                and self.maneuver_request.value["request_id"] >= 0
                and self.maneuver_request.value["request_id"]
                    != self.active_request_id
            ):
                self.set_targets(0.0, 0.0, "stop")
                self.state = self.S0_IDLE


            if self.state == self.S0_IDLE:

                if self.update_requests(): #check if a new request id and updates requests
                    imu = self.sensor_data.value.get("imu")

                    if not self.mode: #no mode set in request
                        self.set_targets(0.0, 0.0, "stop")
                        self.maneuver_status.set({
                            "ID": self.active_request_id,
                            "status": "imu failed"})

                    #go into state based on mode
                    elif self.mode == "line follow" and not self.sensor_data.value["all_black"]:
                        self.state = self.S2_FOLLOW_LINE

                    elif self.mode == "lane change":
                        if imu is not None: #check if the imu has data
                            self.theta_ref = imu[0] #yaw angle
                            #self.direction = 1 if self.lane_change_dir.value == "left" else -1 (just chang right)
                            self.direction = -1
                            self.displacement = 0.0
                            self.passed_center = False #for start of lane change
                            self.last_position = (self.left_position_cm.value + self.right_position_cm.value) / 2
                            self.state = self.S3_MERGE_LANE

                        else:
                            self.set_targets(0.0, 0.0, "stop")
                            self.maneuver_status.set({
                                "ID": self.active_request_id,
                                "status": "failed",
                            })

                    elif self.mode == "stop":
                        #set left and right target shares for motor task
                        self.set_targets(0.0, 0.0, "stop")
                        self.state = self.S4_STOP_MOTOR

                    elif self.mode == "blind drive forward":
                        self.state = self.S5_BLIND_DRIVE_F

                    elif self.mode == "blind drive reverse":
                        self.state = self.S6_BLIND_DRIVE_R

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

            #follow line then go back to idle
            elif self.state == self.S2_FOLLOW_LINE:
                    line_position = self.sensor_data.value.get("line")
                    if line_position is None:
                        line_position = 0.0
                    base = float(self.starting_speed) #set varriable for base wheel speed
                    #set left and right target value shares for the motor task based on line pos. and base wheel speed
                    self.set_targets(base * (1 - self.MAX_TURN_RATIO * line_position / 25),
                                     base * (1 + self.MAX_TURN_RATIO * line_position / 24)) #may need to reverse sign if goes away from line

            elif self.state == self.S3_MERGE_LANE:
                #update imu data
                imu = self.sensor_data.value.get("imu")
                
                #lane change 
                if imu is None:#check if available
                    self.set_targets(0.0, 0.0, "stop")
                    self.maneuver_status.set({
                    "ID": self.active_request_id,
                    "status": "failed",
                })
                    self.state =self.S0_IDLE

                else:
                    #yaw angle (heading) relative ot the starting yaw angle
                    theta = ((imu[0] - self.theta_ref) + 180) % 360 - 180
                    position = (self.left_position_cm.value + self.right_position_cm.value) / 2 #center pos.
                    #sideways displacement is sin(relative yaw angle)*change in poition
                    self.displacement += sin(radians(theta)) * (position - self.last_position)
                    self.last_position = position
                    #if passed half way then reverse curve
                    if abs(self.displacement) >= self.LANE_DISTANCE / 2 and not self.passed_center:
                        self.direction *= -1 #to the right
                        self.passed_center = True
                    #report completion then back to idle once yaw angle is near zero
                    if abs(theta) <= 10 and self.passed_center:
                        self.set_targets(0.0, 0.0, "stop")
                        self.maneuver_status.set({
                            "ID": self.active_request_id,
                            "status": "complete"
                        })
                        self.state = self.S0_IDLE
                    else:
                        base = self.starting_speed
                        # Vl= Vbase(1-(k*dir))
                        self.set_targets(base * (1 - self.MERGE_TURN_RATIO * self.direction),
                                            base * (1 + self.MERGE_TURN_RATIO * self.direction))


            #left and right targets should be 0 for stop
            elif self.state == self.S4_STOP_MOTOR:
                self.set_targets(0.0, 0.0, "stop")
                self.maneuver_status.set({
                        "ID": self.active_request_id,
                        "status": "complete",
                    })
                self.state = self.S0_IDLE


            # Roll forward at set speed. Read encoders to keep orientation constant.
            elif self.state == self.S5_BLIND_DRIVE_F:
                    base = float(self.maneuver_request.value["speed"]) #set varriable for base wheel speed
                    #set left and right target value shares for the motor task based on line pos. and base wheel speed
                    self.set_targets(base, base, "rad/s")


            elif self.state == self.S6_BLIND_DRIVE_R:
                    base = float(self.maneuver_request.value["speed"]) #set varriable for base wheel speed
                    #set left and right target value shares for the motor task based on line pos. and base wheel speed
                    self.set_targets(-base, -base, "rad/s") #base neg instead of dirrectly changing driver sign
                

            # Control motors to do an on-the-spot rotation to point ROMI at a given angle. 
            elif self.state == self.S7_POINT_AT_ANGLE: #currently only configures absolute heading
                imu = self.sensor_data.value.get("imu") #fresh imu data
                if imu is None:#check if available
                    self.set_targets(0.0, 0.0, "stop")
                    self.maneuver_status.set({
                    "ID": self.active_request_id,
                    "status": "failed",
                })
                    self.state =self.S0_IDLE
                
                else:
                    current_heading = imu[0]
                    target_heading = self.starting_angle

                    #wrap the heading angle
                    heading_error = ((target_heading - current_heading + 180) % 360) - 180

                    if abs(heading_error) <= self.HEADING_TOLLERANCE:
                        self.set_targets(0.0, 0.0, "stop")

                    else:
                        turn_speed = self.HEADING_KP * (heading_error)
                        max_turn_speed = abs(float(self.starting_speed))

                        if turn_speed > max_turn_speed:
                            turn_speed = max_turn_speed

                        elif turn_speed < -max_turn_speed:
                            turn_speed = -max_turn_speed

                        self.set_targets(-turn_speed, turn_speed)

            yield self.state

    def update_requests(self):
        """displacement, angle, and speed request for current course state"""
        if ( #accept new id
            self.maneuver_request.value["request_id"] >= 0 
            and self.maneuver_request.value["request_id"] != self.active_request_id
            ):
            #update request id
            self.active_request_id = self.maneuver_request.value["request_id"]
            #update request values if new id
            self.starting_displacement = self.maneuver_request.value["distance"]
            self.starting_angle = self.maneuver_request.value["angle"]
            self.starting_speed = self.maneuver_request.value["speed"]
            self.starting_omega = self.maneuver_request.value["omega"]
            self.mode:str = self.maneuver_request.value["mode"]
            return True
        return False


    #function for setting left and right targets value shares for motor task
    def set_targets(self, left, right, mode="rad/s"):
        self.left_target.set(float(left))
        self.right_target.set(float(right))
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