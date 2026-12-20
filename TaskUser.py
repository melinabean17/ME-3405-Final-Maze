#UI 
#from taskmotor import TaskMotor
import pyb
#from pyb import USB_VCP, UART

from array import array
from time import ticks_ms, ticks_diff

class TaskUser:
    def __init__(self, data_list, run_list, duty, kP, setpoint_r, setpoint_l, left_motor, right_motor, line_run, line_start, base_speed, duration_s, line_header, follow_line=True, kP_line=None):
        self.menu = ("+------------------------------------------------------------------------------+\n"
        "| ME 4305 Romi Tuning Interface Help Menu                                      |\n"
        "+-----+------------------------------------------------------------------------+\n"
        "| h/H | Print help menu                                                        |\n"
        #"| d/D | Enter the duty cycle for the next open-loop test                       |\n"
        "| s/S | Enter the setpoint for the next closed-loop test                       |\n"
        "| k   | Enter the motor gain for the next closed-loop test                     |\n"
        "| K   | Enter the line follow gain                                             |\n"
        "| x/X | Stop the current run                                                   |\n"
        "| g/G | GO!                                                                    |\n"
        "| l/L | Trigger step response sequence on left motor and print results         |\n"
        "| r/R | Trigger step response sequence on right motor and print results        |\n"
        "| e/E | Exit program                                                           |\n"
        "+-----+------------------------------------------------------------------------+\n")

        self.STATE = 1
        self.wait = 2
        self.help = 1
        self.left = 3
        self.right = 4
        self.exit = 5
        self.getduty = 6
        self.setduty = 7
        self.getsetpoint = 8
        self.getkP = 9
        self.go = 10
        self.getkl = 11
        self.start_button = pyb.Switch()
        self.ser = pyb.USB_VCP()
        self.data_list = data_list
        self.row_width = 6
        self.empty_row = array('f')
        self.run_list = run_list
        self.duty = duty
        #self.setpoint = setpoint
        self.char_buf: list = []
        self.digits: set = set(map(str, range(10)))
        self.term: set = {"\r", "\n"}
        self.done = False
        self.done2 = False
        self.done3 = False
        self.end = False
        #self.duty = 0.0
        self.printing_data = False
        self.kP = kP
        self.kP_line = kP_line
        self.left_motor = left_motor
        self.right_motor = right_motor
        self.line_run = line_run
        self.line_start = line_start
        self.base_speed = base_speed
        self.duration_s = duration_s
        self.line_header = line_header
        self.follow_line = follow_line
        self.setpoint_r = setpoint_r
        self.setpoint_l = setpoint_l
        self.stop_reason = [""]
        
        
    def getEnd(self):
        return self.end

    def run(self):
        stable = sample = self.start_button.value()
        changed_at = ticks_ms()
        while True:
            now = ticks_ms()
            pressed = self.start_button.value()
            start_pressed = False
            if pressed != sample:
                sample = pressed
                changed_at = now
            elif sample != stable and ticks_diff(now, changed_at) >= 30:
                stable = sample
                start_pressed = stable

            if self.line_run[0]:
                elapsed_s = ticks_diff(ticks_ms(), self.line_start[0]) / 1000
                if elapsed_s >= self.duration_s:
                    self.line_run[0] = False

            # Check stop commands while running or printing data.
            if (self.line_run[0] or self.run_list[0] or self.run_list[1] or self.printing_data):
                if self.ser.any():
                    char_in = self.ser.read(1).decode().lower()

                    if char_in == "e":
                        self.line_run[0] = False
                        self.run_list[0] = False
                        self.run_list[1] = False
                        self.left_motor.set_effort(0)
                        self.right_motor.set_effort(0)
                        raise KeyboardInterrupt

                    elif char_in == "x":
                        self.line_run[0] = False
                        self.run_list[0] = False
                        self.run_list[1] = False
                        self.left_motor.set_effort(0)
                        self.right_motor.set_effort(0)

            # Send one complete row from the shared array.
            if self.data_list and (
                self.line_run[0]
                or not (self.run_list[0] or self.run_list[1])
            ):
                
                row_width = self.row_width
                print(*self.data_list[:row_width], sep=",")
                self.data_list[:row_width] = self.empty_row

            # Finish after the motors stop and all data has printed.
            elif (self.printing_data and not self.line_run[0] and not self.run_list[0] and not self.run_list[1]):
                if self.stop_reason[0]:
                    print("STOP:", self.stop_reason[0])
                print("End of data")
                self.printing_data = False

            # Only process menu commands while idle.
            elif not (self.line_run[0] or self.run_list[0] or self.run_list[1] or self.printing_data):

                if self.STATE == self.wait:
                    if start_pressed:
                        self.STATE = self.go
                    elif self.ser.any():
                        char_in = self.ser.read(1).decode()
                        # Read the character when ready and decode into a string
                        print(char_in)
                        # Process each character appropriately after a state transition
                        if char_in.lower() == "v":
                            if hasattr(self, "report_sensors"):
                                self.report_sensors()
                            else:
                                print("Sensor check requires maze mode")
                        elif char_in in {"H", "h"}:
                            self.STATE = self.help
                        elif char_in in {"D", "d"}:
                            self.STATE = self.getduty
                        elif char_in in {"L", "l"}:
                            self.STATE = self.left
                        elif char_in in {"R", "r"}:
                            self.STATE = self.right
                        elif char_in in {"E", "e"}:    
                            print("Program Exited")
                            self.STATE = self.exit
                        elif char_in in {"S", "s"}:
                            self.ser.write("\r\nEnter velocity setpoint: ")
                            self.STATE = self.getsetpoint
                        elif char_in in {"k"}:
                            self.ser.write("\r\nEnter proportional gain K_p: ")
                            self.STATE = self.getkP
                        elif char_in in {"K"}:
                            if self.kP_line is None:
                                self.ser.write("\r\nPass the shared line gain to TaskUser before using K.\r\n")
                            else:
                                self.ser.write("\r\nEnter line gain K_l: ")
                                self.STATE = self.getkl
                        elif char_in in {"g", "G"}:
                            if not (self.line_run[0] or self.run_list[0] or self.run_list[1] or self.printing_data):
                                self.STATE = self.go
                elif self.STATE == self.help:
                    print(self.menu)
                    self.STATE = self.wait
                elif self.STATE == self.left:
                    self.row_width = 6
                    self.run_list[0] = True
                    self.run_list[1] = False
                    self.printing_data = True
                    self.STATE = self.wait
                elif self.STATE == self.right:
                    self.row_width = 6
                    self.run_list[0] = False
                    self.run_list[1] = True
                    self.printing_data = True
                    self.STATE = self.wait
                elif self.STATE == self.exit:
                    raise KeyboardInterrupt
                elif self.STATE == self.go:
                    self.data_list[:] = array('f')
                    self.row_width = 6
                    # Individual motor tests use separate menu commands. 
                    self.run_list[0] = False
                    self.run_list[1] = False
                    #self.printing_data = True
                    self.stop_reason[0] = ""
                    #self.STATE = self.wait
    
                    if self.follow_line:
                        #sets motors to base speed defined in main
                        self.setpoint_r[0] = self.base_speed[0]
                        self.setpoint_l[0] = self.base_speed[0]
                        #print(self.line_header)
                        header_fields = self.line_header.split(",")
                        print("in follow_line")
                        for i in range(len(header_fields)):
                            if header_fields[i].startswith("Kp_motor="):
                                header_fields[i] = "Kp_motor={}".format(self.kP[0])
                            elif header_fields[i].startswith("Kp_line=") and self.kP_line is not None:
                                header_fields[i] = "Kp_line={}".format(self.kP_line[0])
                            elif header_fields[i].startswith("base_speed_rad_s="):
                                header_fields[i] = "base_speed_rad_s={}".format(self.base_speed[0])
                        print(",".join(header_fields))
                        #print("time_s,centroid_mm")
                        if "mode=lane_change" in self.line_header:
                            self.row_width = 9
                            print(
                                "time_s,state,yaw_request_rad_s,yaw_rate_rad_s,"
                                "psi_rad,v_m_s,y_hat_m,centroid_mm,cleared_original"
                            )
                        elif "mode=imu_yaw" in self.line_header:
                            self.row_width = 5
                            print("time_s,yaw_rate_rad_s,psi_rad,v_m_s,y_hat_m")
                        else:
                            self.row_width = 2
                            print("time_s,centroid_mm")
                        self.line_start[0] = ticks_ms()
                        self.line_run[0] = True
                    else:
                        print(
                            "voltage_cmd_V,time_s,position_rad,"
                            "velocity_rad_s,setpoint_rad_s,estimated_velocity_rad_s"
                        )
                        self.run_list[0] = True
                        self.run_list[1] = True
    
                    self.printing_data = True
                    self.STATE = self.wait
                elif self.data_list:
                    if self.follow_line:
                        row_width = 2
                    else:
                        row_width = 5
    
                    print(*self.data_list[:row_width], sep=",")
                    self.data_list[:row_width] = array('f')
    
                ## Motor tasks clear their flags after stopping; then finish the line dataset.
                elif (self.printing_data and not self.line_run[0] and not self.run_list[0] and not self.run_list[1]):
                    print("End of data")
                    self.printing_data = False
                    print(self.prompt)

                elif self.STATE == self.getduty:
                    if not self.done:
                        if self.ser.any():
                            
                            char_in = self.ser.read(1).decode()

                            if char_in in {"e", "E"}:
                                self.line_run[0] = False
                                self.run_list[0] = False
                                self.run_list[1] = False
                                self.left_motor.set_effort(0)
                                self.right_motor.set_effort(0)
                                raise KeyboardInterrupt

                            if char_in in self.digits:
                                self.ser.write(char_in)
                                self.char_buf.append(char_in)
                            
                            elif char_in == "-" and len(self.char_buf) == 0:
                                self.ser.write(char_in)
                                self.char_buf.append(char_in)
                            
                            elif char_in == "\x7f" and len(self.char_buf) > 0:
                                self.ser.write(char_in)
                                self.char_buf.pop()
            
                            elif char_in == ".":
                                if char_in in self.char_buf:
                                    self.ser.write(char_in)  
                                    self.ser.write("\r\nToo many decimals\r\n")
                                    self.char_buf = []
                                else:
                                    self.char_buf.append(char_in)  
                                    self.ser.write(char_in)  
                            
                            elif char_in in self.term:
                             
                                if "".join(self.char_buf) in {"", "-", ".", "-."} or abs(float("".join(self.char_buf)))>100:
                                    self.ser.write("\r\n")
                                    self.ser.write("Value not changed\r\n")
                                    self.char_buf = []
                                    self.done = True
                                    
                                elif self.char_buf != ["-"]:
                                    self.ser.write("\r\n")
                                    self.duty[0] = float("".join(self.char_buf))
                                    self.ser.write(f"Value set to {self.duty[0]}\r\n")
                                    self.char_buf = []
                                    self.done = True
                            else:
                                self.ser.write(f"\r\nInvalid character: {char_in}\r\n")    
                    else:
                        self.STATE = self.wait
                        self.done = False
                elif self.STATE == self.getsetpoint:
                    if not self.done2:
                        if self.ser.any():
                            
                            char_in = self.ser.read(1).decode()

                            if char_in in {"e", "E"}:
                                self.line_run[0] = False
                                self.run_list[0] = False
                                self.run_list[1] = False
                                self.left_motor.set_effort(0)
                                self.right_motor.set_effort(0)
                                raise KeyboardInterrupt

                            if char_in in self.digits:
                                self.ser.write(char_in)
                                self.char_buf.append(char_in)
                            
                            elif char_in == "-" and len(self.char_buf) == 0:
                                self.ser.write(char_in)
                                self.char_buf.append(char_in)
                            
                            elif char_in == "\x7f" and len(self.char_buf) > 0:
                                self.ser.write(char_in)
                                self.char_buf.pop()
            
                            elif char_in == ".":
                                if char_in in self.char_buf:
                                    self.ser.write(char_in)  
                                    self.ser.write("\r\nToo many decimals\r\n")
                                    self.char_buf = []
                                else:
                                    self.char_buf.append(char_in)  
                                    self.ser.write(char_in)  
                            
                            elif char_in in self.term:
                             
                                if "".join(self.char_buf) in {"", "-", ".", "-."} or abs(float("".join(self.char_buf)))>35:
                                    self.ser.write("\r\n")
                                    self.ser.write("Value not changed\r\n")
                                    self.char_buf = []
                                    self.done2 = True
                                    
                                elif self.char_buf != ["-"]:
                                    self.ser.write("\r\n")
                                    #self.setpoint[0] = float("".join(self.char_buf))
                                    #self.ser.write(f"Value set to {self.setpoint[0]}\r\n")
                                    self.setpoint_r[0] = float("".join(self.char_buf))
                                    self.setpoint_l[0] = self.setpoint_r[0]
                                    if self.follow_line:
                                        self.base_speed[0] = self.setpoint_r[0]
                                    self.ser.write(f"Value set to {self.setpoint_r[0]}\r\n")
                                    self.char_buf = []
                                    self.done2 = True
                            else:
                                self.ser.write(f"\r\nInvalid character: {char_in}\r\n")     
                    else:
                        self.STATE = self.wait
                        self.done2 = False
                elif self.STATE == self.getkP:
                    if not self.done3:
                        if self.ser.any():
                            
                            char_in = self.ser.read(1).decode()

                            if char_in in {"e", "E"}:
                                self.line_run[0] = False
                                self.run_list[0] = False
                                self.run_list[1] = False
                                self.left_motor.set_effort(0)
                                self.right_motor.set_effort(0)
                                raise KeyboardInterrupt

                            if char_in in self.digits:
                                self.ser.write(char_in)
                                self.char_buf.append(char_in)
                            
                            elif char_in == "-" and len(self.char_buf) == 0:
                                self.ser.write(char_in)
                                self.char_buf.append(char_in)
                            
                            elif char_in == "\x7f" and len(self.char_buf) > 0:
                                self.ser.write(char_in)
                                self.char_buf.pop()
            
                            elif char_in == ".":
                                if char_in in self.char_buf:
                                    self.ser.write(char_in)  
                                    self.ser.write("\r\nToo many decimals\r\n")
                                    self.char_buf = []
                                else:
                                    self.char_buf.append(char_in)  
                                    self.ser.write(char_in)  
                            
                            elif char_in in self.term:
                             
                                if "".join(self.char_buf) in {"", "-", ".", "-."} or abs(float("".join(self.char_buf)))>100:
                                    self.ser.write("\r\n")
                                    self.ser.write("Value not changed\r\n")
                                    self.char_buf = []
                                    self.done3 = True
                                    
                                elif self.char_buf != ["-"]:
                                    self.ser.write("\r\n")
                                    self.kP[0] = float("".join(self.char_buf))
                                    self.ser.write(f"Value set to {self.kP[0]}\r\n")
                                    self.char_buf = []
                                    self.done3 = True
                            else:
                                self.ser.write(f"\r\nInvalid character: {char_in}\r\n")                 
                    else:
                        self.STATE = self.wait
                        self.done3 = False
                        #print("test2")
                elif self.STATE == self.getkl:
                    if not self.done3:
                        if self.ser.any():
                            
                            char_in = self.ser.read(1).decode()

                            if char_in in {"e", "E"}:
                                self.line_run[0] = False
                                self.run_list[0] = False
                                self.run_list[1] = False
                                self.left_motor.set_effort(0)
                                self.right_motor.set_effort(0)
                                raise KeyboardInterrupt

                            if char_in in self.digits:
                                self.ser.write(char_in)
                                self.char_buf.append(char_in)
                            
                            elif char_in == "-" and len(self.char_buf) == 0:
                                self.ser.write(char_in)
                                self.char_buf.append(char_in)
                            
                            elif char_in == "\x7f" and len(self.char_buf) > 0:
                                self.ser.write(char_in)
                                self.char_buf.pop()
            
                            elif char_in == ".":
                                if char_in in self.char_buf:
                                    self.ser.write(char_in)  
                                    self.ser.write("\r\nToo many decimals\r\n")
                                    self.char_buf = []
                                else:
                                    self.char_buf.append(char_in)  
                                    self.ser.write(char_in)  
                            
                            elif char_in in self.term:
                                
                                if "".join(self.char_buf) in {"", "-", ".", "-."} or abs(float("".join(self.char_buf)))>100:
                                    self.ser.write("\r\n")
                                    self.ser.write("Value not changed\r\n")
                                    self.char_buf = []
                                    self.done3 = True
                                    
                                elif self.char_buf != ["-"]:
                                    self.ser.write("\r\n")
                                    #self.kP[0] = float("".join(self.char_buf))
                                    #self.ser.write(f"Value set to {self.kP[0]}\r\n")
                                    self.kP_line[0] = float("".join(self.char_buf))
                                    self.ser.write(f"Value set to {self.kP_line[0]}\r\n")
                                    self.char_buf = []
                                    self.done3 = True
                            else:
                                self.ser.write(f"\r\nInvalid character: {char_in}\r\n")                 
                    else:
                        self.STATE = self.wait
                        self.done3 = False
                        #print("test2")


                    yield 
                yield
            yield
#maybe missing a yield here or one extra yield in the wrong place, but it works so ¯\_(ツ)_/¯
