from line_sensor import LineSensor
from time import ticks_us
from tshare import Share


# Define constants


# States
S0_IDLE = 0
S1_GET_CENTROID = 1

class TaskSensor():
    '''Task that handles sensors and shares relavent data'''


    def __init__(self, line_sensor: LineSensor, sensor_flag: Share, sensor_data: Share) -> None:
        self.line_sensor = line_sensor
        self.sensor_flag = sensor_flag
        self.sensor_data = sensor_data # Data dictionary

        self.state = S0_IDLE


    def run(self):
        # TaskSensor generator

        while True:
            # Wait for collection signal
            if self.state == S0_IDLE:
                if self.sensor_flag.value == True:
                    self.state = S1_GET_CENTROID


            # scheduler set sampling period.
            elif self.state == S1_GET_CENTROID:
                if self.sensor_flag.value:

                    line_data = self.line_sensor.read_centroid()
                    #copy the sensor attributes into shared dictionary
                    self.sensor_data.value["all_black"] = self.line_sensor.all_black
                    self.sensor_data.value["white_background"] = self.line_sensor.white_background
                    self.sensor_data.value["line_detected"] = self.line_sensor.line_detected
                    self.sensor_data.value["sensor_time_us"] = ticks_us()
                    self.sensor_data.value["line"] = line_data


                # Check if data collection is dissabled
                if self.sensor_flag.value == False:
                    self.sensor_data.value["line"] = None
                    self.sensor_data.value["line_detected"] = False
                    self.sensor_data.value["sensor_time_us"] = None
                    self.state = S0_IDLE

            yield self.state