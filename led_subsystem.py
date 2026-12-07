import wpilib
from commands2 import Subsystem, Command

class LEDSubsystem(Subsystem):
   def __init__(self) -> None:
       super().__init__()      # Call the initialization routing of the parent Object

       self.kLEDBuffer = 26      # Number of LEDs

       # Instantiate the LED Object on RoboRIO PWM Pin 5
       self.LED = wpilib.AddressableLED(5)   # New maximum is 5

       # Create an array of data to hold the color of each LED
       self.ledData = [wpilib.AddressableLED.LEDData() for _ in range(self.kLEDBuffer)]

       # Store what the last hue of the first pixel is
       self.rainbowFirstPixelHue = 0

       # Set the number of LEDs in the LED Array
       self.LED.set_length(self.kLEDBuffer)

       # Push the array of LED color information into the physical LED strip
       self.LED.set_data(self.ledData)

       print (">>>> Robot Initialization complete in __init__ in LEDSubsystem.py")

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

   def joystickControlsColor(self, xInput, yInput):
       # Loop through the array and load it with color. 
       for i in range(self.kLEDBuffer):
           hue = int(90 + (xInput * 90))          #  Resulting range is 0 to 180
           brigthness = int(128 + (yInput * 128)) #  Resulting range is 0 to 255
           # Set the value
           self.ledData[i].set_hsv(hue, 255, brigthness)
           self.LED.set_data(self.ledData)
           print("Joystick: X-Axis: %:", int(100*xInput), " Y-Axis %: ",
           int(100*yInput),  "   Hue: ", hue, "     Brightness: ", brigthness )

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

   def rainbow(self):
    #    print ("Rainbow")
       # Loop thru the array and load it with color.  In this case a changing rainbow
       for i in range(self.kLEDBuffer):
           # Calculate the hue - hue is easier for rainbows because the color
           # shape is a circle so only one value needs to precess
           hue = (self.rainbowFirstPixelHue + (i * 180 / self.kLEDBuffer)) % 180
           # Set the value
           self.ledData[i].set_hsv(int(hue), 255, 128)
       # Increase by to make the rainbow "move"
       self.rainbowFirstPixelHue += 3
       # Check bounds
       self.rainbowFirstPixelHue %= 180
       self.LED.set_data(self.ledData)

# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

   def red(self):
       for i in range(self.kLEDBuffer):
           hue = 0  # red
           self.ledData[i].set_hsv(int(hue), 255, 128)
       self.LED.set_data(self.ledData)
     
# - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -
