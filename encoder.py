
from time import ticks_ms, ticks_diff   # Use to get dt value in update()
import pyb
import math

class Encoder:
    '''A quadrature encoder decoding interface encapsulated in a Python class'''

    def __init__(self, tim, chan_1, chan_2 , chA, chB):     #chA and chB are the actual pins
        '''Initializes an Encoder object'''
    
        self.position   = 0     # Total accumulated position of the encoder
        self.prev_count = 0     # Counter value from the most recent update
        self.delta      = 0     # Change in count between last two updates
        self.dt         = 0     # Amount of time between last two updates
        self.AutoReload      = 65535 # timer counter range   
        self.tic        = 0
        self.toc        = 0 
        self.var        = str

        self.tim_n = pyb.Timer(tim, period = 0xFFFF, prescaler = 0)
        self.tim_n.channel(chan_1, pin=chA, mode=pyb.Timer.ENC_AB)
        self.tim_n.channel(chan_2, pin=chB, mode=pyb.Timer.ENC_AB)

        # Establish the initial counter and time references.
        self.prev_count = self.tim_n.counter()
        self.toc = ticks_ms()
    
    def update(self):
        '''Update accumulated position and account for timer rollover.'''

        self.tic = ticks_ms()

        # Read the hardware counter once for this update.
        current_count = self.tim_n.counter()
        self.delta = current_count - self.prev_count

        # Correct for a 16-bit counter rollover.
        if self.delta < -(self.AutoReload + 1) / 2:
            self.delta += self.AutoReload + 1
            self.var = "A"

        elif self.delta > (self.AutoReload + 1) / 2:
            self.delta -= self.AutoReload + 1
            self.var = "B"

        else:
            self.var = "C"

        # Accumulate position without wrapping at one revolution.
        self.position += self.delta

        # Save the same counter reading for the next update.
        self.prev_count = current_count

        self.dt = ticks_diff(self.tic, self.toc)
        self.toc = self.tic

        return self.var
            
    def get_position(self):
        '''Returns the most recently updated value of position as determined
           within the update() method'''
        #self.update()
        #self.position += self.delta
        return self.position
            
    def get_velocity(self):
        '''Returns a measure of velocity using the the most recently updated
           value of delta as determined within the update() method'''
        #self.update()
        #print(self.dt)
        return self.delta/self.dt
    
    def zero(self):
        '''Sets the present encoder position to zero and causes future updates
           to measure with respect to the new zero position'''
        self.position = 0
        return self.position
        
    