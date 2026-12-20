import pyb

class Bump:
    def __init__(self):
        self.press = False
        self.left_bump = pyb.Pin(pyb.Pin.cpu.H0, pyb.Pin.IN, pyb.Pin.PULL_UP)
        self.right_bump = pyb.Pin(pyb.Pin.cpu.B7, pyb.Pin.IN, pyb.Pin.PULL_UP)

    def showPress(self):
        while True:
            if(self.left_bump.value() == 0):
                self.press = True
                print(self.press)
            elif(self.right_bump.value() == 0):
                self.press = True
                print(self.press)
            else:
                self.press = False
                print(self.press)
                
    def check(self):
        print(self.left_bump.value())
