import time
import math
import RPi.GPIO as GPIO

class MotorControl:
    def __init__(self):
        # Set up GPIO mode and clean up previous settings
        GPIO.setmode(GPIO.BCM)
        GPIO.cleanup()

        # Encoder pin definitions
        self.ENCODER_A_LEFT = 13
        self.ENCODER_B_LEFT = 19
        self.ENCODER_A_RIGHT = 23
        self.ENCODER_B_RIGHT = 24

        # Motor control pin definitions
        self.MOTOR_A_PIN1 = 17
        self.MOTOR_A_PIN2 = 27
        self.ENABLE_A = 26
        self.MOTOR_B_PIN1 = 20
        self.MOTOR_B_PIN2 = 21
        self.ENABLE_B = 18

        # Odometry parameters
        self.WHEEL_RADIUS = 0.027  # Wheel radius in meters
        self.WHEEL_BASE = 0.171  # Distance between the wheels in meters
        self.TICKS_PER_REVOLUTION = 900  # Encoder ticks per wheel revolution

        # Distance per encoder tick
        self.DISTANCE_PER_TICK = (2 * math.pi * self.WHEEL_RADIUS) / self.TICKS_PER_REVOLUTION

        # Initialize encoder counts
        self.encoder_count_left = 0
        self.encoder_count_right = 0

        # Initialize position and orientation
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # PID control parameters
        self.kp = 0.5
        self.ki = 0.0
        self.kd = 0.5

        # Variables for PID control
        self.error_integral = 0
        self.previous_error = 0

        # Set up encoder pins as input with pull-up resistors
        GPIO.setup(self.ENCODER_A_LEFT, GPIO.IN, pull_up_down=GPIO.PUD_UP)
        GPIO.setup(self.ENCODER_B_LEFT, GPIO.IN, pull_up_down=GPIO.PUD_UP)
        GPIO.setup(self.ENCODER_A_RIGHT, GPIO.IN, pull_up_down=GPIO.PUD_UP)
        GPIO.setup(self.ENCODER_B_RIGHT, GPIO.IN, pull_up_down=GPIO.PUD_UP)

        # Set up motor control pins as outputs
        GPIO.setup(self.MOTOR_A_PIN1, GPIO.OUT)
        GPIO.setup(self.MOTOR_A_PIN2, GPIO.OUT)
        GPIO.setup(self.ENABLE_A, GPIO.OUT)
        GPIO.setup(self.MOTOR_B_PIN1, GPIO.OUT)
        GPIO.setup(self.MOTOR_B_PIN2, GPIO.OUT)
        GPIO.setup(self.ENABLE_B, GPIO.OUT)

        # Set up ultrasonic sensor pins
        GPIO.setup(self.ULTRASONIC_TRIGGER, GPIO.OUT)
        GPIO.setup(self.ULTRASONIC_ECHO, GPIO.IN)

        # Initialize PWM signals for motors
        self.pwm_a = GPIO.PWM(self.ENABLE_A, 1000)  # PWM frequency for Motor A
        self.pwm_b = GPIO.PWM(self.ENABLE_B, 1000)  # PWM frequency for Motor B

        self.pwm_a.start(0)  # Start with 0% duty cycle
        self.pwm_b.start(0)  # Start with 0% duty cycle

        # Add event detection for encoders
        GPIO.add_event_detect(self.ENCODER_A_LEFT, GPIO.RISING, callback=self.update_encoder_left)
        GPIO.add_event_detect(self.ENCODER_A_RIGHT, GPIO.RISING, callback=self.update_encoder_right)

    def update_encoder_left(self, channel):
        self.encoder_count_left += 1

    def update_encoder_right(self, channel):
        self.encoder_count_right += 1

    def move_forward(self, target_distance, target_speed=80):
        # Reset encoder counts
        self.encoder_count_left = 0
        self.encoder_count_right = 0

        # Initialize PWM duty cycles
        duty_cycle_left = target_speed
        duty_cycle_right = target_speed

        # Set the initial motor directions
        GPIO.output(self.MOTOR_A_PIN1, GPIO.HIGH)
        GPIO.output(self.MOTOR_A_PIN2, GPIO.LOW)
        GPIO.output(self.MOTOR_B_PIN1, GPIO.HIGH)
        GPIO.output(self.MOTOR_B_PIN2, GPIO.LOW)

        # Start the motors with the initial duty cycle
        self.pwm_a.ChangeDutyCycle(duty_cycle_left)
        self.pwm_b.ChangeDutyCycle(duty_cycle_right)

        while True:
            # Read the current encoder counts
            count_left = self.encoder_count_left
            count_right = self.encoder_count_right

            # Reset encoder counts
            self.encoder_count_left = 0
            self.encoder_count_right = 0

            # Odometry calculations
            D_L = self.DISTANCE_PER_TICK * count_left
            D_R = self.DISTANCE_PER_TICK * count_right
            average_distance = (D_L + D_R) / 2
            delta_x = average_distance * math.cos(self.theta)
            delta_y = average_distance * math.sin(self.theta)

            # Update x, y positions
            self.x += delta_x
            self.y += delta_y

            # Calculate the speed error
            error = count_left - count_right

            # Calculate the integral of the error
            self.error_integral += error

            # Calculate the derivative of the error
            error_derivative = error - self.previous_error

            # Compute the control signal using PID formula
            control_signal = (self.kp * error) + (self.ki * self.error_integral) + (self.kd * error_derivative)

            # Update previous error for next derivative calculation
            self.previous_error = error

            # Adjust the PWM duty cycles based on the control signal
            duty_cycle_left -= control_signal
            duty_cycle_right += control_signal

            # Constrain duty cycles between 0 and 100
            duty_cycle_left = max(0, min(100, duty_cycle_left))
            duty_cycle_right = max(0, min(100, duty_cycle_right))

            # Update the PWM signals
            self.pwm_a.ChangeDutyCycle(duty_cycle_left)
            self.pwm_b.ChangeDutyCycle(duty_cycle_right)

            # Check if target distance is reached
            if math.sqrt(self.x ** 2 + self.y ** 2) >= target_distance:
                break

            # Short delay to avoid overloading the CPU
            time.sleep(0.02)

        # Stop the motors after the target distance is reached
        self.pwm_a.ChangeDutyCycle(0)
        self.pwm_b.ChangeDutyCycle(0)
    def rotate(self, target_angle, speed=90):
        arc_length = (abs(target_angle) / 360.0) * math.pi * self.WHEEL_BASE
        target_ticks = int(arc_length / self.DISTANCE_PER_TICK)

        self.encoder_count_left = 0
        self.encoder_count_right = 0

        if target_angle > 0:
            GPIO.output(self.MOTOR_A_PIN1, GPIO.HIGH)
            GPIO.output(self.MOTOR_A_PIN2, GPIO.LOW)
            GPIO.output(self.MOTOR_B_PIN1, GPIO.LOW)
            GPIO.output(self.MOTOR_B_PIN2, GPIO.HIGH)
        else:
            GPIO.output(self.MOTOR_A_PIN1, GPIO.LOW)
            GPIO.output(self.MOTOR_A_PIN2, GPIO.HIGH)
            GPIO.output(self.MOTOR_B_PIN1, GPIO.HIGH)
            GPIO.output(self.MOTOR_B_PIN2, GPIO.LOW)

        self.pwm_a.ChangeDutyCycle(speed)
        self.pwm_b.ChangeDutyCycle(speed)

        while True:
            count_left = abs(self.encoder_count_left)
            count_right = abs(self.encoder_count_right)

            if count_left >= target_ticks or count_right >= target_ticks:
                break

            error = count_left - count_right
            control_signal = self.kp * error

            duty_cycle_left = speed - control_signal
            duty_cycle_right = speed + control_signal

            duty_cycle_left = max(0, min(100, duty_cycle_left))
            duty_cycle_right = max(0, min(100, duty_cycle_right))

            self.pwm_a.ChangeDutyCycle(duty_cycle_left)
            self.pwm_b.ChangeDutyCycle(duty_cycle_right)

            time.sleep(0.01)

        self.pwm_a.ChangeDutyCycle(0)
        self.pwm_b.ChangeDutyCycle(0)



    def stop_motors(self):
        GPIO.output(self.MOTOR_A_PIN1, GPIO.LOW)
        GPIO.output(self.MOTOR_A_PIN2, GPIO.LOW)
        GPIO.output(self.MOTOR_B_PIN1, GPIO.LOW)
        GPIO.output(self.MOTOR_B_PIN2, GPIO.LOW)
        print("Motors stopped")

    def move_to_point(self, x_target, y_target):
        distance = math.sqrt((x_target - self.x) ** 2 + (y_target - self.y) ** 2)
        angle_to_target = math.degrees(math.atan2(y_target - self.y, x_target - self.x)) - math.degrees(self.theta)

        if angle_to_target > 180:
            angle_to_target -= 360
        elif angle_to_target < -180:
            angle_to_target += 360

        self.x += distance * math.cos(math.radians(self.theta))
        self.y += distance * math.sin(math.radians(self.theta))
        self.theta += angle_to_target
        self.rotate(angle_to_target)
        self.move_forward(distance)

    def return_to_start(self):
        distance_to_start = math.sqrt(self.x ** 2 + self.y ** 2)
        absolute_angle_to_start = math.degrees(math.atan2(self.y, self.x))
        angle_to_start = absolute_angle_to_start - math.degrees(self.theta) - 180
        angle_to_start = (angle_to_start + 180) % 360 - 180

        self.rotate(angle_to_start)
        self.move_forward(distance_to_start)
        self.stop_motors()

        self.x, self.y, self.theta = 0.0, 0.0, 0.0
