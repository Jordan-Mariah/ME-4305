"""this is the nonblocking test for the motor. Here we set up the motor task 
then it can be instantiated by the left and right motors"""
from time import ticks_us, ticks_ms, ticks_diff, ticks_add
from driver import Motor
from encoder import Encoder
from tshare import Share
from math import pi, isfinite, sin, radians
import line_sensor # Only for constant access. Maybe a better solution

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

    #constants for imu loading
    IMU_WAIT_MS = 1000
    IMU_MAX_AGE_MS = 250
    TURN_TIMEOUT_MS = 10000 #10s turn max
    TURN_SIGN = -1 #easy to change if wrong turn dirretion

    # Other task constants
    KP: float = 0.001
    KI: float = 0.00
    KD: float = 0
    KM: float = 0.7 # V / (rad/s)
    MAX_TURN_RATIO: float = 0.5 # Max multiplier applied to target speed to stay on line
    MERGE_TURN_RATIO: float = 0.2 # Multiplier applied to target speed when changing lanes]
    HEADING_TOLLERANCE: float = 3.0 #starting tollerance (TUNE)
    HEADING_KP: float = 0.1 #this is a complete guess rn (TUNE)
    DRIVE_HEADING_KP = 0.05  # starting wheel rad/s correction per degree to correct blind drive drift
    MAX_DRIVE_CORRECTION = 0.5  # max wheel-speed correction in rad/s.
    DRIVE_TURN_SIGN = -1  # may change to 1 if turnign away from target (left or right commanded in taskcourse)
    LINE_LOSS_GRACE_MS = 200
    LINE_WAIT_MS = 1000
    LINE_MAX_AGE_US = 250_000
    LANE_DISTANCE: float = 20.0
    LANE_TIMEOUT_MS = 15000
    LANE_HEADING_TOLERANCE = 3.0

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
                 test_flags=(), period_ms=30, estop_latch=None):
        #Pull args
        self.estop_latch = estop_latch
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
            if self.estop_latch is not None and self.estop_latch.value:
                self.set_targets(0.0, 0.0, "stop")
                self.active_request_id = self.maneuver_request.value["request_id"]
                self.maneuver_status.set({"ID": self.active_request_id, "status": "aborted"})
                self.state = self.S0_IDLE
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
                and self.maneuver_request.value["request_id"] >= 0
                and self.maneuver_request.value["request_id"]
                    != self.active_request_id
            ):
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
                    elif self.mode == "line follow":
                        self.line_start_ms = ticks_ms()
                        self.line_lost_ms = None
                        self.line_has_data = False
                        self.state = self.S2_FOLLOW_LINE
                        self.follow_line_step()

                    elif self.mode == "lane change":
                        self.lane_start_ms = ticks_ms()
                        self.theta_ref = None
                        self.direction = -1
                        self.displacement = 0.0
                        self.passed_center = False
                        self.state = self.S3_MERGE_LANE
                        self.lane_change_step()

                    elif self.mode == "stop":
                        #set left and right target shares for motor task
                        self.set_targets(0.0, 0.0, "stop")
                        self.state = self.S4_STOP_MOTOR

                    elif self.mode == "blind drive":
                        self.drive_start_ms = ticks_ms()
                        self.drive_heading = None
                        self.set_targets(0.0, 0.0, "stop")
                        self.state = self.S5_BLIND_DRIVE_F

                    elif self.mode == "blind drive reverse":
                        self.drive_start_ms = ticks_ms()
                        self.drive_heading = None
                        self.set_targets(0.0, 0.0, "stop")
                        self.state = self.S6_BLIND_DRIVE_R

                    elif self.mode == "angle point":
                        self.turn_start_ms = ticks_ms()
                        self.turn_has_imu = False
                        self.set_targets(0.0, 0.0, "stop")#stop any prev. movements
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
                self.follow_line_step()

            elif self.state == self.S3_MERGE_LANE:
                self.lane_change_step()

            #left and right targets should be 0 for stop
            elif self.state == self.S4_STOP_MOTOR:
                self.set_targets(0.0, 0.0, "stop")
                self.maneuver_status.set({
                        "ID": self.active_request_id,
                        "status": "complete",
                    })
                self.state = self.S0_IDLE


            # Roll forward at set speed. Read encoders to keep orientation constant.
            elif self.state in (self.S5_BLIND_DRIVE_F, self.S6_BLIND_DRIVE_R):
                now = ticks_ms()
                imu = self.sensor_data.value.get("imu")

                imu_ready = (
                    imu is not None
                    and isfinite(imu[0])
                    and 0 <= ticks_diff(now, imu[2]) <= self.IMU_MAX_AGE_MS
                )

                if not imu_ready:
                    self.set_targets(0.0, 0.0, "stop")

                    # Allow a little startup time but then fail if data gone once starting
                    if (
                        self.drive_heading is not None
                        or ticks_diff(now, self.drive_start_ms) >= self.IMU_WAIT_MS
                    ):
                        #stop motor and note failure
                        self.maneuver_status.set({
                            "ID": self.active_request_id,
                            "status": "failed",
                        })
                        self.state = self.S0_IDLE
                        print("in the Blind drive the IMU was unavailable/old data")

                else:
                    # initial heading capture
                    if self.drive_heading is None:
                        self.drive_heading = imu[0] #store heading throughout driving

                    heading_error = (
                        (self.drive_heading - imu[0] + 180) % 360
                    ) - 180

                    base = float(self.starting_speed)
                    if self.state == self.S6_BLIND_DRIVE_R:
                        base = -abs(base)

                    # correction must be limmited so wheels dont reverse-oops
                    correction_limit = min( # how much correcton can change wheel speed
                        self.MAX_DRIVE_CORRECTION,
                        abs(base),
                    )

                    correction = self.DRIVE_HEADING_KP * heading_error
                    correction = max( #same limmiting idea
                        -correction_limit,
                        min(correction, correction_limit),
                    )

                    correction *= self.DRIVE_TURN_SIGN #convert the correction to actual steering change
                    self.set_targets(base - correction, base + correction)


            # Control motors to do an on-the-spot rotation to point ROMI at a given angle. 
            elif self.state == self.S7_POINT_AT_ANGLE: #currently only configures absolute heading

                now = ticks_ms()
                elapsed = ticks_diff(now, self.turn_start_ms)
                imu = self.sensor_data.value.get("imu")

                # TaskImu publishes (heading_deg, yaw_rad_s, timestamp_ms).
                imu_ready = ( #is IMU reading usable
                    imu is not None
                    and isfinite(imu[0])
                    and 0 <= ticks_diff(now, imu[2]) <= self.IMU_MAX_AGE_MS
                )

                if elapsed >= self.TURN_TIMEOUT_MS:#timeout if turn too sole
                    self.finish_turn("failed", "turn timeout")#just testing indicator

                elif not imu_ready: #if imu readings are missing or old
                    self.set_targets(0.0, 0.0, "stop")

                    # Allow startup time, but fail if readings disappear during a turn.
                    if self.turn_has_imu or elapsed >= self.IMU_WAIT_MS:
                        self.finish_turn("failed", "IMU unavailable or stale")

                else:#get current and target heading
                    self.turn_has_imu = True
                    current_heading = imu[0]
                    target_heading = self.starting_angle
                    max_turn_speed = abs(float(self.starting_speed))

                    if (
                        not isfinite(target_heading)
                        or not isfinite(max_turn_speed)
                        or max_turn_speed == 0
                    ):
                        self.finish_turn("failed", "invalid angle or speed")

                    else:#calc shorted error dir.
                        heading_error = (
                            (target_heading - current_heading + 180) % 360
                        ) - 180

                        #complete if corrected adequately
                        if abs(heading_error) <= self.HEADING_TOLLERANCE:
                            self.finish_turn("complete")

                        #else contiue correcting
                        else:
                            turn_speed = self.HEADING_KP * heading_error
                            turn_speed = max(
                                -max_turn_speed,
                                min(turn_speed, max_turn_speed),
                            )

                            turn_speed *= self.TURN_SIGN #apply dirrection of turn
                            self.set_targets(-turn_speed, turn_speed)

            yield self.state

    def lane_change_step(self):
        now = ticks_ms()
        elapsed = ticks_diff(now, self.lane_start_ms)
        #update imu data
        imu = self.sensor_data.value.get("imu")

        imu_ready = (
            imu is not None
            and isfinite(imu[0])
            and 0 <= ticks_diff(now, imu[2]) <= self.IMU_MAX_AGE_MS
        )

        #lane change 
        if elapsed >= self.LANE_TIMEOUT_MS:
            self.finish_maneuver("failed", "lane change timeout")

        #error for lane change not working
        elif not imu_ready:
            self.set_targets(0.0, 0.0, "stop")
            #lanechange already recieved valid imu heading or timeout has passed
            if self.theta_ref is not None or elapsed >= self.IMU_WAIT_MS:
                self.finish_maneuver("failed", "IMU unavailable or stale")

        else:
            position = (self.left_position_cm.value + self.right_position_cm.value) / 2 #center pos.
            if self.theta_ref is None:
                self.theta_ref = imu[0] #start heading
                self.last_position = position #starting encoder position

            #yaw angle (heading) relative ot the starting yaw angle
            theta = ((imu[0] - self.theta_ref + 180) % 360) - 180
            #sideways displacement is sin(relative yaw angle)*change in poition
            self.displacement += sin(radians(theta)) * (position - self.last_position)
            self.last_position = position
            #if passed half way then reverse curve
            if abs(self.displacement) >= self.LANE_DISTANCE / 2 and not self.passed_center:
                self.direction *= -1
                self.passed_center = True
            #report completion then back to idle once yaw angle is near zero
            if self.passed_center and abs(theta) <= self.LANE_HEADING_TOLERANCE: #may need to tune this heading tollerance
                print("estimation of the Lane displacement: {:.1f} cm".format(self.displacement))
                base = abs(float(self.starting_speed))
                self.set_targets(base, base)
                self.finish_maneuver("complete", stop=False)
            else:
                base = abs(float(self.starting_speed))
                # Vl= Vbase(1-(k*dir))
                self.set_targets(base * (1 - self.MERGE_TURN_RATIO * self.direction),
                                 base * (1 + self.MERGE_TURN_RATIO * self.direction))

    def follow_line_step(self):
        line_position = self.sensor_data.value.get("line")
        sensor_time = self.sensor_data.value.get("sensor_time_us")
        line_ready = ( #store ready conditionals
            sensor_time is not None
            and 0 <= ticks_diff(ticks_us(), sensor_time) <= self.LINE_MAX_AGE_US
        )
        if not line_ready: #if data is missing or old
            self.set_targets(0.0, 0.0, "stop") #stop and report faiul
            if self.line_has_data or ticks_diff(ticks_ms(), self.line_start_ms) >= self.LINE_WAIT_MS:
                self.finish_maneuver("failed", "line data unavailable or stale")
        #treat as a course marker
        elif self.sensor_data.value.get("all_black"):
            self.line_has_data = True
            self.line_lost_ms = None
            base = float(self.starting_speed)
            self.set_targets(base, base)
        elif line_position is None: #no line detected
            self.line_has_data = True #new data
            if self.line_lost_ms is None: #line loss timer start here
                self.line_lost_ms = ticks_ms()
            #if line stays missing beyond allowed time then fail
            if ticks_diff(ticks_ms(), self.line_lost_ms) >= self.LINE_LOSS_GRACE_MS:
                self.finish_maneuver("failed", "line loss timeout")
            else:
                base = float(self.starting_speed)
                self.set_targets(base, base)
        elif not isfinite(line_position): #invalid position measurement
            self.finish_maneuver("failed", "invalid line position")
        else:#actual line following math (everything before was just failure cases or all black stop)
            self.line_has_data = True
            self.line_lost_ms = None
            base = float(self.starting_speed) #set varriable for base wheel speed
            correction = self.MAX_TURN_RATIO * max(-1.0, min(line_position / 24.0, 1.0))
            self.set_targets(base * (1 - correction), base * (1 + correction))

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


    def finish_maneuver(self, status, reason=None, stop=True):
        if stop or status != "complete":
            self.set_targets(0.0, 0.0, "stop")
        self.maneuver_status.set({
            "ID": self.active_request_id,
            "status": status,
        })
        self.state = self.S0_IDLE
        print("maneuver ID {}: {}".format(self.active_request_id, status))
        if reason is not None:
            print("Reason:", reason)

    def finish_turn(self, status, reason=None):
        self.set_targets(0.0, 0.0, "stop")
        self.maneuver_status.set({
            "ID": self.active_request_id,
            "status": status,
        })
        self.state = self.S0_IDLE

        print("ID ofAngle turn {}: {}".format(self.active_request_id, status))
        if reason is not None:
            print("Angle turn:", reason)

    def set_targets_rot(self, speed, omega, mode="rad/s"):
        # Convert speed to cm/s for rotation calculation
        speed_cm = speed * self.WHEEL_RADIUS
        
        left_target_cm = speed_cm - (omega * self.TRACK_WIDTH)
        right_target_cm = speed_cm + (omega * self.TRACK_WIDTH)

        # Convert back to rad/s to ensure new set_target behavior is same as old
        left_target_rad = left_target_cm / self.WHEEL_RADIUS
        right_target_rad = right_target_cm / self.WHEEL_RADIUS

        self.set_targets(left_target_rad, right_target_rad, mode)