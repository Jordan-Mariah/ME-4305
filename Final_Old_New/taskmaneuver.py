"""this is the nonblocking test for the motor. Here we set up the motor task 
then it can be instantiated by the left and right motors"""
from time import ticks_us, ticks_diff, ticks_add
from driver import Motor
from encoder import Encoder
from tshare import Share
from taskcourse import TaskCourse
from math import pi, isfinite, sin, radians
import line_sensor # Only for constant access. Maybe a better solution
<<<<<<< HEAD
from PIDcontroler import PID

SensorData = dict
ManeuverRequest = dict

=======
from maneuver_request import ManeuverRequest
from sensor_data import SensorData
from PIDcontroler import PID

>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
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
    
    HEADING_KP: float = 0.1 #this is a complete guess rn (TUNE)
    HEADING_KI: float = 0.0 #this is a complete guess rn (TUNE)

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
<<<<<<< HEAD
                 lane_change_dir:Share, following_target:Share, stop_latch: Share, maneuver_request:Share, maneuver_status: Share, 
=======
                 lane_change_dir:Share, following_target:Share, maneuver_request:Share, maneuver_status: Share, 
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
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
<<<<<<< HEAD
        self.stop_latch = stop_latch
=======
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
        self.maneuver_request: ManeuverRequest = maneuver_request.value
        self.maneuver_status = maneuver_status
        self.following_target = following_target
        self.test_flags = test_flags
        if period_ms <= 0:
            raise ValueError("Maneuver period must be positive")
        self.period_ms = period_ms

        # Create line follow PI controller
        self.line_PI = PID(kp=self.HEADING_KP, ki=self.HEADING_KI)

        # Set starting values
        self.lin_disp_ref = 0.0
        self.rad_disp_ref = 0.0
        self.relative_displacement = 0.0
        self.relative_rotation = 0.0

        # Zero displacement values
        self.sensor_data["linear_displacement"] = 0.0
        self.sensor_data["angular_displacement"] = 0.0
        self.state = self.S0_IDLE
        self.active_request_id = -1

    def run(self):
        # Keep the generator alive so the scheduler can run future requests.
        while True:
<<<<<<< HEAD

            if self.stop_latch.value:
                self.set_targets(0.0, 0.0, "stop")
                self.state = self.S0_IDLE
                self.active_request_id = self.maneuver_request["request_id"]

                yield self.state
                continue

=======
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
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
                self.set_targets(0.0, 0.0, "stop")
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
                    elif self.mode == "line follow": #and not self.sensor_data.value["all_black"]:
                        self.line_PI.reset()
                        self.state = self.S2_FOLLOW_LINE

                    elif self.mode == "stop":
                        #set left and right target shares for motor task
                        self.state = self.S4_STOP_MOTOR

                    elif self.mode == "blind drive":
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

            #follow line then go back to idle
            elif self.state == self.S2_FOLLOW_LINE:
                    # Get line displacement in cm. Center if no line detected TODO? handle line loss
                    line_position = self.sensor_data["line"]
                    if line_position is None:
                        line_position = 0.0

                    # Run controller itteration
                    omega_correction = self.line_PI.next_output(0, line_position) * -1 # positive line_position: right from center, positive omega: CCW
                    self.set_targets_rot(self.starting_speed, -omega_correction)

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
                    self.set_targets_rot(self.starting_speed, self.starting_omega, "rad/s")

                
            # Control motors to do an on-the-spot rotation to point ROMI at a given angle. 
            elif self.state == self.S7_POINT_AT_ANGLE: #currently only configures absolute heading
                imu = self.sensor_data["imu"] #fresh imu data
<<<<<<< HEAD
                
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
=======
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
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0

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
<<<<<<< HEAD
            self.starting_angle = self.maneuver_request["angle"] # angle input is degrees
=======
            self.starting_angle = self.maneuver_request["angle"] # * (180 / (2*pi)) # angle input is degrees
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
            self.starting_speed = self.maneuver_request["speed"]
            self.starting_omega = self.maneuver_request["omega"]
            self.mode:str = self.maneuver_request["mode"]

            # Set reference displacements to current ASSUMES NEW MANEUVER ALLWAYS RESETS RELATIVE POSITION!!!!!!
            self.lin_disp_ref = self.sensor_data["linear_displacement"]
            self.rad_disp_ref = self.sensor_data["angular_displacement"]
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