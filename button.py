import pyb

class Button:
    def __init__(self, button):
        self.press = False
        button=pyb.Pin.cpu.button
    def showPress(self):
        if