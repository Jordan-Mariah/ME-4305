"""Cooperative velocity/gain entry and response transmission."""
# type: ignore
from pyb import USB_VCP
from tshare import Share
from math import isfinite
from time import ticks_ms, ticks_diff
from discrete_pi import DiscretePI
from maneuver_request import ManeuverRequest




#steps
#prompt user for input
#go into FSM depending on user string response
class TaskUser:


    #State definitions
    S0_AWAIT_COMMAND = 0
    S1_PROCESS_COMMAND = 1
    S2_AWAIT_DIGIT_INPUT = 2
    S3_PROCESS_DIGIT_INPUT = 3



    #Other constants
    VALID_DIGITS: set = set(map(str, range(10)))
    TERMINATORS: set = {"\r", "\n"}

    LINE_HEADER = "Begin motor-test data"

    LINE_COLUMNS = "time_us,setpoint_rad_s,velocity_rad_s,estimated_velocity_rad_s,limited_voltage_V"
    LINE_FOOTER = "End of motor-test data"
    LINE_READY = "Ready for next test"


    def __init__(self, left_test_flag: Share, right_test_flag: Share, left_data: Share, right_data: Share, next_effort: Share, line_follow_flag: Share, lane_change_flag: Share, lane_change_dir: Share, start_event: Share, selected_track: Share, maneuver_request: Share, imu_flag: Share, following_target: Share, serial: USB_VCP, next_kp=None, motor_period_ms=100, ui_period_ms=0, battery_voltage=None, sensor_flag=None, motor_test=None, sensor_data=None, maneuver_status=None, stop_latch=None, estop_latch=None, bump_reader=None, course_status=None, button_reader=None):

        #initialize at the begining of the task
        # initialize all of the data as finite objects in task user
        self.sensor_flag = sensor_flag
        self.left_test_flag = left_test_flag
        self.right_test_flag = right_test_flag
        self.line_follow_flag = line_follow_flag
        self.lane_change_flag = lane_change_flag
        self.lane_change_dir = lane_change_dir
        self.course_status = course_status
        self.button_reader = button_reader
        self.estop_latch = estop_latch
        self.bump_reader = bump_reader
        self.stop_latch = stop_latch
        self.start_flag = start_event
        self.selected_track = selected_track
        self.manuever_request: ManeuverRequest = maneuver_request.value
        #added this sensor flag 
        self.sensor_flag = sensor_flag
        self.imu_flag = imu_flag
        self.following_target = following_target
        self.left_data = left_data
        self.right_data = right_data
        self.next_effort = next_effort
        #The proportional gain is set through p/P- shared
        self.next_kp = next_kp
        self.serial = serial
        self.motor_period_ms = motor_period_ms
        self.ui_period_ms = ui_period_ms
        self.battery_voltage = battery_voltage
        self.motor_test = motor_test
        self.exit_initiated = False
        #imu varriables
        self.maneuver_status = maneuver_status
        self.sensor_data = sensor_data
        self.show_imu = False
        self.last_imu_print_ms = ticks_ms()
        self.imu_reference_heading = None


        # Task variables
        self.new_char = ""
        self.out_buff: list[str] = []
        self.current_test: str = ""
        self.next_angle = Share(90.0, float)
        self.entry_target = self.next_effort
        self.entry_invalid = False
        self.skip_lf = False
        self.run_setpoint = 0.0
        self.run_kp = 0.0

        #allows us to keep track of exported rows and bytes not yet accepted by USB
        self.export_index = 0
        self.pending_output = b""
        self.export_phase = "header"

        #here we store the output gain
        #if no gainw as shared use .001 for the gain
        # Make sure there is no residual data in left data buffer before starting new test
        #store Kp and velocity had to get help from copiolot on structureing flag conditionals
        # check for residual data in right data buffer before starting new test
        #* Read the preallocated response dictionary.
        #check if motor is already running, then make flag so that TaskMotor starts the right motor test
        # Enter detected: go back to await
        self.state = self.S0_AWAIT_COMMAND


    #added a way to enter velocity and proportional gain as a user
    def print_help(self):
        print('+------------------------------------------------------------------------------+')
        print('| ME 4305 Romi Tuning Interface Help Menu |')
        print('+-----+------------------------------------------------------------------------+')
        print('| h/H | Print help menu |')
        print('| c/C | Start course sequence |')
        print('| t/T | Start test sequence |')
        print('| v/V | Enter velocity setpoint rad/s |')
        print('| l/L | Right lane change |')
        print('| x/X | Disable IMU updates for failure test |')
        print('| q/Q | Show maneuver request and status |')
        print('| p/P | Enter proportional gain in V/(rad/s) |')
        print('| w/W | Start line following |')
        print('| s/S | Stop line following |')
        print('| f/F | Start blind drive |')
        print('| r/R | Reverse blind drive |')
        print('| g/G | Enter the target heading [deg] |')
        print('| a/A | point at an angle |')
        print('| i/I | test a few imu headings |')
        print('| z/Z | Reset bump stop after releasing contacts |')
        print('| e/E | Exit interface |')
        print('+-----+------------------------------------------------------------------------+')
        print('Validation: signed decimal velocity +/-1000 rad/s; Kp 0.1000; max 24 characters.')

    #returns true if test running, requested, or sending data and otherwise false

    def run(self):
        self.print_help()

        while True:

            # display menu one time and keep looping through the state machine
            if self.state == self.S0_AWAIT_COMMAND: 
                #see if incoming bytes are available
                if self.serial.any():
                    #reads one byte and sets it to 
                    # type: ignore
                    buff: bytes = self.serial.read(1)
                    #convert byutes into character and set new_char
                    self.new_char = buff.decode()
                    self.state = self.S1_PROCESS_COMMAND

            elif self.state == self.S1_PROCESS_COMMAND:

                # Convert recieved char to a lowercase 
                low_char = self.new_char.lower()
                if self.estop_latch is not None and self.estop_latch.value and low_char in ("c", "t", "f", "r", "a", "w", "l"):
                    print("Bump sens press stop latched so release contacts and reset with z")
                    self.new_char = ""
                    self.state = self.S0_AWAIT_COMMAND
                    yield self.state
                    continue
                # go back to waiting for a command unless user says to go to a number entry state
                self.state = self.S0_AWAIT_COMMAND


                #check if exit requested
                if low_char == "e":
                    if self.motor_test is not None and self.motor_test["active"]:
                        self.motor_test["motors"][0].finish_test("aborted")

                    self.line_follow_flag.set(False)
                    if self.sensor_flag is not None:
                        self.sensor_flag.set(False)

                    #send request for program exit
                    #exit even if theres an unfinished numeric entry.
                    self.exit_initiated = True
                    return


                #here stop the line following, but keep going in the program
                elif low_char == "s":
                    if self.stop_latch is not None:
                        self.stop_latch.set(True)
                    self.start_flag.set(False) 
                    if self.motor_test is not None and self.motor_test["active"]:
                        self.motor_test["motors"][0].finish_test("aborted")

                    #motor tests and line following -stop
                    #from refactoring we now have a left and right test flag
                    self.left_test_flag.set(False)
                    self.right_test_flag.set(False)
                    self.show_imu = False
                    self.imu_reference_heading = None
                    self.imu_flag.set(False)
                    if self.sensor_flag is not None:
                        self.sensor_flag.set(False)

                    self.line_follow_flag.set(False)
                    self.lane_change_flag.set(False)

                    self.manuever_request["mode"] = "stop"
                    self.manuever_request["speed"] = 0.0
                    self.manuever_request["distance"] = -1.0
                    self.manuever_request["angle"] = 0.0
                    self.manuever_request["omega"] = 0.0

                    # Publish after setting all request fields.
                    self.manuever_request["request_id"] += 1
                    self.state = self.S0_AWAIT_COMMAND


                elif low_char == "w":
                    self.line_follow_flag.value = True
                    self.sensor_flag.value = True
                    self.manuever_request["distance"] = -1
                    self.manuever_request["angle"] = -1
                    self.manuever_request["speed"] = self.next_effort.value
                    self.manuever_request["mode"] = "line follow"
                    self.manuever_request["omega"] = 0.0
                    self.manuever_request["request_id"] += 1
                    self.state = self.S0_AWAIT_COMMAND

                elif low_char == "f":
                    self.imu_flag.set(True)
                    self.manuever_request["mode"] = "blind drive"
                    self.manuever_request["speed"] = self.next_effort.value
                    self.manuever_request["distance"] = -1.0
                    self.manuever_request["angle"] = 0.0
                    self.manuever_request["omega"] = 0.0

                    self.manuever_request["request_id"] += 1
                    self.state = self.S0_AWAIT_COMMAND

                elif low_char == "r":
                    self.imu_flag.set(True)
                    self.manuever_request["mode"] = "blind drive reverse"
                    self.manuever_request["speed"] = abs(self.next_effort.value)
                    self.manuever_request["distance"] = -1.0
                    self.manuever_request["angle"] = 0.0
                    self.manuever_request["omega"] = 0.0
                    self.manuever_request["request_id"] += 1
                    self.state = self.S0_AWAIT_COMMAND

                elif low_char == "a":
                    self.imu_flag.set(True)
                    self.manuever_request["mode"] = "angle point"
                    self.manuever_request["speed"] = self.next_effort.value
                    self.manuever_request["angle"] = self.next_angle.value
                    self.manuever_request["distance"] = -1
                    self.manuever_request["omega"] = 0.0

                    # Publish a new ID after setting the fields.
                    self.manuever_request["request_id"] += 1
                    self.state = self.S0_AWAIT_COMMAND

                elif low_char == "l":
                    self.imu_flag.set(True)
                    self.manuever_request["mode"] = "lane change"
                    self.manuever_request["speed"] = abs(self.next_effort.value)
                    self.manuever_request["distance"] = -1.0
                    self.manuever_request["angle"] = 0.0
                    self.manuever_request["omega"] = 0.0
                    self.manuever_request["request_id"] += 1
                    self.state = self.S0_AWAIT_COMMAND

                elif low_char == "x":
                    # thius disaable the measurements without neeeding a stop request
                    self.imu_flag.set(False)
                    print(" IMU updates disabled for failure test")
                    self.state = self.S0_AWAIT_COMMAND

                elif low_char == "z":
                    if self.estop_latch is None or self.bump_reader is None:
                        print("the Bump stop is not configured")
                    elif not self.bump_reader.contacts_released():
                        print("Release both bump inputs before reset")
                    else:
                        self.start_flag.set(False)
                        self.manuever_request.update(mode="stop", speed=0.0, distance=-1.0, angle=0.0, omega=0.0)
                        self.manuever_request["request_id"] += 1
                        if self.stop_latch is not None:
                            self.stop_latch.set(True)
                        self.estop_latch.set(False)
                        print("** Bump stop reset; robot remains stopped")
                    self.state = self.S0_AWAIT_COMMAND

                elif low_char == "q":
                    print(" Start event:", self.start_flag.value, "track:", self.selected_track.value)
                    print(" Bump latch:", self.estop_latch.value if self.estop_latch is not None else None,
                          "stop pending:", self.stop_latch.value if self.stop_latch is not None else None)
                    if self.bump_reader is not None:
                        print(" Bumps released:", self.bump_reader.contacts_released())
                    if self.course_status is not None:
                        print(" Course:", self.course_status.value)
                    if self.button_reader is not None:
                        print("*B1 stable:", self.button_reader.stable_level,
                              "armed:", self.button_reader.armed,
                              "debounce state:", self.button_reader.state)

                    if self.maneuver_status is not None:
                        print("Maneuver status:", self.maneuver_status.value)
                    print("Most recent request:", self.manuever_request)
                    self.state = self.S0_AWAIT_COMMAND

                elif low_char == "i":
                    if self.sensor_data is None:
                        print(" IMU share missing")

                    else:
                        self.show_imu = not self.show_imu
                        self.imu_reference_heading = None
                        self.last_imu_print_ms = ticks_ms()

                        if self.show_imu:
                            # stop motor tests before the manual IMU test.
                            if self.motor_test is not None and self.motor_test["active"]:
                                self.motor_test["motors"][0].finish_test("aborted")
                            self.left_test_flag.set(False)
                            self.right_test_flag.set(False)
                            # stoo then testing imu readings
                            self.line_follow_flag.set(False)
                            self.lane_change_flag.set(False)

                            self.manuever_request["mode"] = "stop"
                            self.manuever_request["speed"] = 0.0
                            self.manuever_request["distance"] = -1.0
                            self.manuever_request["angle"] = 0.0
                            self.manuever_request["omega"] = 0.0
                            self.manuever_request["request_id"] += 1

                            self.imu_flag.set(True)
                            print(" Rotate robot by hand")

                        else:
                            # imu reading left of rother maneuvers
                            print(" IMU display disablde")

                    self.state = self.S0_AWAIT_COMMAND

                #print help menu
                elif low_char == "h":
                    self.print_help()
                    self.state = self.S0_AWAIT_COMMAND


                elif low_char in ("v", "p", "g"):

                    #get reference to left motor shared dict
                    #initialize the shared varriables that will recieve the number
                    #entry target share is based on if the user enters v or p or none
                    self.entry_target = (self.next_angle if low_char == "g" else
                                         self.next_effort if low_char == "v" else self.next_kp)
                    #print error if share not supplied
                    if self.entry_target is None:
                        self.serial.write(b"Gain share is not yet configured\r\n")
                        self.state = self.S0_AWAIT_COMMAND
                    else:
                        prompt = "Enter velocity setpoint [rad/s]:" if low_char == "v" else "Enter Kp [V/(rad/s)]:"
                        if low_char == "g":
                            prompt = " Enter an absolute heading in[deg]:"
                        self.serial.write((prompt + "\r\n").encode())
                        self.out_buff = []
                        self.entry_invalid = False
                        self.state = self.S2_AWAIT_DIGIT_INPUT


                #c for starting course through serial
                elif low_char == "c":
                    self.selected_track.value = "course"
                    self.start_flag.set(True)

                elif low_char == "t":
                    self.selected_track.value = "test"
                    self.start_flag.set(True)
                    

                self.new_char = ""

            #check for bytes then read byte then convert byte to text and process text
            elif self.state == self.S2_AWAIT_DIGIT_INPUT:
                #Keep checking for new inputs in buffer
                if self.serial.any():
                    buff: bytes = self.serial.read(1)
                    self.new_char = buff.decode()
                    self.state = self.S3_PROCESS_DIGIT_INPUT


            #if exit then request termination
            elif self.state == self.S3_PROCESS_DIGIT_INPUT:

                #stops goes through numeric even for a bad entry
                if self.new_char.lower() == "s":
                    self.out_buff = []
                    self.entry_invalid = False
                    self.state = self.S1_PROCESS_COMMAND
                    yield self.state
                    continue

                #Digit input logic tree:
                if self.new_char.lower() == "e":
                    self.line_follow_flag.set(False)
                    if self.sensor_flag is not None:
                        self.sensor_flag.set(False)

                    self.exit_initiated = True
                    return


                #skip newline if enter already happened(had toroubles with entering twice)
                if self.skip_lf and self.new_char == "\n":
                    self.skip_lf = False
                #if the ending char is a newline it is the end of the entry
                elif self.new_char in self.TERMINATORS:
                    self.skip_lf = self.new_char == "\r"
                    #validate the entry
                    try:
                        if self.entry_invalid:
                            raise ValueError("Malformed entry")
                        value = float("".join(self.out_buff))
                        #reject entries with mag greater 1000
                        if not isfinite(value) or abs(value) > 1000:
                            raise ValueError("Nonfinite or out of range")
                        #gain must be positive
                        if self.entry_target is self.next_kp and value < 0:
                            raise ValueError("Kp must be nonnegative")
                        self.entry_target.set(value)
                        self.serial.write(("\r\nValue set to {}\r\n".format(value)).encode())

                    except (ValueError, OverflowError): 
                        #if cant validate or convert then report error and keep old valid settings
                        self.serial.write(("\r\nInvalid input; value unchanged: {}\r\n".format(
                            self.entry_target.value)).encode())

                    self.state = self.S0_AWAIT_COMMAND
                    self.out_buff = []
                    self.new_char = ""
                    yield self.state
                    continue


                #handling delete and backspace
                elif self.new_char in ("\b", "\x7f"):
                    if self.out_buff:
                        self.out_buff.pop()
                        self.serial.write(b"\b \b")


                #accept numeric entries (valid ones)
                elif (self.new_char in self.VALID_DIGITS
                      or (self.new_char == "." and "." not in self.out_buff)
                      or (self.new_char in ("-", "+") and not self.out_buff)):
                    self.skip_lf = False
                    if len(self.out_buff) < 24:
                        self.serial.write(self.new_char.encode())
                        self.out_buff.append(self.new_char)
                    else:
                        self.entry_invalid = True
                else:

                    # Reject malformed entries -dont silently dropping characters
                    self.entry_invalid = True

                self.new_char = ""
                #clear invalid flag, numeric text, and wait for num now
                self.state = self.S2_AWAIT_DIGIT_INPUT

                
            # Display shared IMU readings without blocking 
            if self.show_imu and self.sensor_data is not None:
                now = ticks_ms()
                if ticks_diff(now, self.last_imu_print_ms) >= 200:
                    self.last_imu_print_ms = now
                    imu = self.sensor_data.value.get("imu")
                    if imu is None:
                        print("wit for IMU data")
                    elif not isfinite(imu[0]):
                        print("Invalid IMU heading")
                    elif not 0 <= ticks_diff(now, imu[2]) <= 250:
                        print("IMU data is stale")
                    else:
                        heading = imu[0]
                        if self.imu_reference_heading is None:
                            self.imu_reference_heading = heading
                        error = (
                            (self.imu_reference_heading - heading + 180) % 360
                        ) - 180
                        print(
                            "Heading: {:.1f} deg & Error: {:.1f} deg".format(
                                heading, error
                            )
                        )

            yield self.state