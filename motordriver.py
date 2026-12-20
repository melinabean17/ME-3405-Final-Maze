from pyb import Pin, Timer

class MotorDriver:

    def __init__(self, pwm_pin: Pin, dir_pin: Pin,
                 nslp_pin: Pin, tim: Timer, chan: int):

        # Store a copy of each input parameter as an attribute
        self._dir_pin = Pin(dir_pin, mode=Pin.OUT_PP)
        self._nslp_pin = Pin(nslp_pin, mode=Pin.OUT_PP)
        self._pwm_chan = tim.channel(chan,
                                     pin=pwm_pin,
                                     mode=Timer.PWM,
                                     pulse_width_percent=0)
                                              
    def enable(self):
        self._nslp_pin.high()
    def disable(self):
        self._nslp_pin.low()
        self.set_effort(0)
        
    def set_effort(self, effort: float):
        
        if effort <= 100 and effort >= -100:
            if effort > 0:
                self._nslp_pin.high() 
                self._dir_pin.low()
            elif effort < 0:
                self._nslp_pin.high() 
                self._dir_pin.high()
            else:
                self._nslp_pin.low()
            self._pwm_chan.pulse_width_percent(abs(effort))
        else:
            pass


# Code in the following block will run when this file is run as a script, but not when used as a module in other files.
if __name__ == "__main__":
    # Both motors can use the same timer but different channels
    pwm_tim = Timer(2, freq=20_000)
    left_motor = MotorDriver(Pin.cpu.B11, Pin.cpu.B8, Pin.cpu.B10, pwm_tim, 4)
    right_motor = MotorDriver(Pin.cpu.B3, Pin.cpu.B6, Pin.cpu.B9, pwm_tim, 2)
    
    left_motor.enable()
    right_motor.enable()
    
    left_motor.set_effort(42)
    right_motor.set_effort(-42)

    left_motor.disable()
    right_motor.disable()
