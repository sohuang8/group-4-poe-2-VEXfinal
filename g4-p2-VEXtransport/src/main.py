# ---------------------------------------------------------------------------- #
#                                                                              #
# 	Module:       main.py                                                      #
# 	Author:       Sophia Huang                                                 #
# 	Created:      5/31/2026, 8:49:23 AM                                        #
# 	Description:  V5 project                                                   #
#                                                                              #
# ---------------------------------------------------------------------------- #

# Library imports
from vex import *

# Brain should be defined by default
brain=Brain()

# -------------- Robot Configuration ----------------
rightMotor = Motor(Ports.PORT7, GearSetting.RATIO_18_1, False)  # Right drivetrain motor
leftMotor = Motor(Ports.PORT2, GearSetting.RATIO_18_1, True)    # Left drivetrain motor
# Set the leftMotor reverse property to True so that when driving forward (or reverse) 
#   turns in the same direction as the right motor.
drivetrain = DriveTrain(leftMotor, rightMotor)                  # Start the motors simultameously
liftMotor = Motor(Ports.PORT3, GearSetting.RATIO_18_1, False)   # Liftarm motor
inertial_1 = Inertial(Ports.PORT5)                              # Inertial Sensor
liftArmRotation = Rotation(Ports.PORT6, False)                  # Liftarm rotation
bumpSwitch = Bumper(brain.three_wire_port. a)                   # Bumper Switch
# -----------------------------------------

# ------------------ Helper Function ----------------------
def bump():
    """
    Hold the program's execution until the button is pressed.
    """
    # Wait for the bump switch to be pressed
    while(bumpSwitch.pressing() == False):
        wait(10, MSEC)  # Debounce the button

        brain.screen.set_cursor(1,1)    # Moving the cursor to position (1,1)
        brain.screen.print("Press the button to start the program")
        pass
    brain.screen.clear_line(1)      # Deleting the text on line 1
    brain.screen.set_cursor(1,1)    # Moving the cursor to position (1,1)
    brain.screen.print("Program executed")
    wait(1, SECONDS)



def inertialCalibration():
    """
    1. Calibrate the inertial sensor
    2. A wait time of 2 seconds is required to calibrate teh sensor
    3. The function is called at the start of the program execution
    """

    brain.screen.clear_screen()
    brain.screen.set_cursor(1,1)
    brain.screen.print("Calibrating the inertial sensor")
    brain.screen.set_cursor(2,1)
    brain.screen.print("Don't move the robot!")
    inertial_1.calibrate()      # Calibrate the inertial sensor

    wait(2, SECONDS)            # Time required to calibrate the sensor

    brain.screen.clear_screen()
    brain.screen.set_cursor(1,1)
    brain.screen.print("Calibration is complete")

def testInertial():
    """
    1. Test the inertial sensor by having it display heading and rotation data.
    2. Press the button to end the test
    """
    brain.screen.clear_screen()
    while(bumpSwitch.pressing() == False):
        wait(10, MSEC) # Debounce the switch
        brain.screen.set_cursor(5,1)
        brain.screen.print("Heading: " + str(inertial_1.heading()))
        brain.screen.set_cursor(6,1)
        brain.screen.print("Rotation: " + str(inertial_1.rotation()))
        brain.screen.set_cursor(8,1)
        brain.screen.print("press the button to end the test.")

    brain.screen.clear_screen()
    brain.screen.print("Inertial test compelte")


def driveStraightData(e):
    """
    1. Report position, rotation and error
    2. Parameter: 3 = error value (setpoint - rotation)
    """

    brain.screen.set_cursor(1,1)
    brain.screen.print("Position: " +  str(leftMotor.position()))   # Return position

    brain.screen.set_cursor(2,1)
    brain.screen.print("Rotataion: " +  str(inertial_1.rotation())) # Return rotation

    brain.screen.set_cursor(3,1)
    brain.screen.print("Error: " +  str(e)) # Return the current error

def stopMotors():
    """
    Stop both motors at the same time.
    """

    drivetrain.stop()
    wait(0.5, SECONDS)  # Allow the robot to stabilize

def driveStriaght(distance, setpoint, motorVelocity):
    """
    1.  distance = distance in inches
    2.  setpoint = 0-deg. for driving striaght
    3.  motorVelocity = nominal velocity (+) => Forward, (-) => Reverse
    """

    inertial_1.reset_rotation() # Reset the rotation value before moving

# Set stopping mode for left and right motors
    leftMotor.set_stopping(COAST) # This mode will help reduce 'lurch'.
    rightMotor.set_stopping(COAST)

    kP = 0.20   # Proportional constant for driving straight
                # Used to calculate the velocity correction term
                # If too small the correction will occur too slowly
                # If too large the system will over-correct
                # Determine the best by iteratively testing

    # Calculate the distance in terms of encoder count
    wheelDiameter = 4   # Units = inches
    wheelCircumference = wheelDiameter * math.pi    # Units = inches

    # distance(ticks) = (distance(inches) / Wheel Circumference) * 360
    distance = (distance/wheelCircumference) * 360  # Units = ticks

    # Reset the motor encoders
    leftMotor.set_position(0, DEGREES)
    rightMotor.set_position(0, DEGREES)

    # Drive straight forward if motor velocity > 0
    if(motorVelocity > 0):
        # Use a while loop track the distance traveled
        while(leftMotor.position() < distance):
            error = (setpoint - inertial_1.rotation())  # Rotation error
            correction = kP * error     # Motor velocity correction term

            # Correct the motor velocities to maintain course
            # If erorr > 0 => drift left
            # If error < 0 => drift right

            leftMotor.set_velocity((motorVelocity + correction), PERCENT)
            rightMotor.set_velocity((motorVelocity - correction), PERCENT)

            # Spin the motors
            drivetrain.drive(FORWARD)

            driveStraightData(error)    # Display current position, rotation & error

        stopMotors()    # Stop both motors when the desired distance is traveled
                        # You will need to account for momentum

    else:
        distance *= -1  # Distance count must be negative for dirivng reverse
        # Use a while loop track the distance traveled
        while(leftMotor.position() > distance):
            error = (setpoint - inertial_1.rotation())  # Rotation error
            correction = kP * error     # Motor velocity correction term

            # Correct the motor velocities to maintain course
            # If erorr > 0 => drift left
            # If error < 0 => drift right

            leftMotor.set_velocity((motorVelocity + correction), PERCENT)
            rightMotor.set_velocity((motorVelocity - correction), PERCENT)

            # Spin the motors
            drivetrain.drive(FORWARD)

            driveStraightData(error)    # Display current position, rotation & error

        stopMotors()    # Stop both motors when the desired distance is traveled
                        # You will need to account for momentum

def turnData(turnError, derivative):
    """
    1. Print the current heading, turning error and turning derivative values
    """

    brain.screen.set_cursor(1,1)
    brain.screen.print("Heading: " +  str(inertial_1.heading()))   # Current heading

    brain.screen.set_cursor(2,1)
    brain.screen.print("Error: " +  str(turnError)) # Current turn error

    brain.screen.set_cursor(3,1)
    brain.screen.print("Derivative: " +  str(derivative)) # Current turn derivative

def pointTurn(setPoint):
    """
    1. Perform a point turn usign the inertial sensor's heading
    2. Proportional and derivative control to maintain accuracy
    """

    brain.screen.clear_screen() # Clera the screen in preparation for turning data

    # Set stopping mode for left and right motors
    leftMotor.set_stopping(BRAKE)
    rightMotor.set_stopping(BRAKE)

    # Calculate the difference between the setpoint and current heading
    difference = setPoint - inertial_1.heading()

    # Want to turn the smallest amount to reach the setpoint (i.e no the reflex angle)
    if(setPoint > inertial_1.heading()):    # Setpoint is greater than current heading
        if(abs(difference) <= 180):         
            clockwise = True                # Turn CW
        else:
            clockwise = False               # Turn CCW
    else:                                   # Setpoint is less than the current heading
        if(abs(difference) <= 180):
            clockwise = False               # Turn CCW
        else:
            clockwise = True                # Turn CW

    # Define P & D constants by testing the robot using CW and CCW turns
    if(clockwise):
        # Set PD constants for turning CW
        kP = 0.0942795
        kD = 0.048

    else:   # P & D values if turning CCW 
        kP = 0.0975
        kD = 0.045

    # Define max turning velocity and previous variables
    maxVelocity = 50    # Units: %
    previousError = 0.0 # Error from the previous run of the while loop

    while(True):

        # Turning Error
        turnError = setPoint - inertial_1.heading()     # Calculate the error

        # Derivative
        derivative = turnError - previousError          # Current error - previous error

        # Stop motors and exit the while() loop if the error and derivative terms are sufficiently
        #   small to ensure that the setpoint was reached with minimal oscillation.
        #   If you only check the error term, momentum will cause the robot to overshoot the target
        #   Including the derivative will ensure the motors stop after oscillation is eliminated.
        if((abs(turnError) < 1) and (abs(derivative) < 0.2)):
            stopMotors()            # Stop the motors
            break                   # Exit the while() loop

        # Calculate the correction term for the motor velocities
        turnCorrection = (kP * turnError) + (kD * derivative)   # P & D control

        # Limit the PD output to remain between -1 and 1
        # This will keep the motor velocity from exceeding its maximum set value
        if(abs(turnCorrection) > 1):
            turnCorrection = 1

        turnVelocity = maxVelocity * turnCorrection

        # Set motor velocities based on the direction (CW or CCW) of turn and the PD output
        if(clockwise):  # Turn clockwise
            leftMotor.set_velocity(turnVelocity)        # Turn the left motor forward
            rightMotor.set_velocity(-1 * turnVelocity)  # Turn the right motor in reverse
            
        else:   # Turn counter clockwise
            leftMotor.set_velocity(-1 * turnVelocity)   # Turn the left motor in reverse
            rightMotor.set_velocity(turnVelocity)       # Turn the right motor forward

        # Spin the motors
        leftMotor.spin(FORWARD)
        rightMotor.spin(FORWARD)

        turnData(turnError, derivative) # Print current heading value

        # Update previousError
        previousError = turnError       # Set previous error = current error

        wait(20, MSEC)

def liftArm(motorVelocity, liftAngle):

    # Configure the lift motor to hold its position
    liftMotor.set_stopping(HOLD)

    liftMotor.set_velocity(motorVelocity, PERCENT)  # Set lift motor velocity

    gearRatio = 5   # 60-T to 12-T
    motorAngularDisplacement = liftAngle * gearRatio    # Calculate the motor axle's angular displacement

    # Spin the motor forward for the given angular displacement
    liftMotor.spin_for(FORWARD, motorAngularDisplacement, DEGREES)
    wait(0.5, SECONDS)


# ----------------------- Define main() ----------------------
def main():
    """
    This is the function that will be executed by the brain
    """

    bump()                  # Call bump() to begin the program

    
    inertialCalibration()   # Calibrate the inertial sensor
    #testInertial()          # Test the inertial heading and rotation values

    driveStriaght(87, 0, 80)    # Move straight towards the post
    liftArm(50, 60)             # Move liftArm up to pick up the object
    driveStriaght(4.5, 0, -50)  # Move backwards towards turning area
    pointTurn(90)               # Turn 90 degrees
    driveStriaght(68, 0, 60)    # Move straight towards box
    pointTurn(45)               # Turn towards box
    driveStriaght(5, 0, 70)     # Move straight to box
    liftArm(60, -60)            # Move liftArm down to drop object
    wait(.25, SECONDS)          # Wait 0.25 seconds
    liftArm(60, 110)            # Move liftArm up for a 90 degree angle
    driveStriaght(1.5, 0, -80)  # Move back from box
    pointTurn(135)              # Turn to move backwards
    driveStriaght(8.5, 0, -80)    # Move backwards to start parking
    pointTurn(90)               # Turn bot to parking posiition
    driveStriaght(32, 0, -80)   # Move to park

# --------------------------------------------------------------

main()