from motorControl import MotorControl
from visionDetection import VisionDetection

if __name__ == '__main__':
    motor_control = MotorControl()
    vision_detection = VisionDetection(motor_control)

    try:
        vision_detection.search_for_ball()
    except KeyboardInterrupt:
        motor_control.stop_motors()
        GPIO.cleanup()
