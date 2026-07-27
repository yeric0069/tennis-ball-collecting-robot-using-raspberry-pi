import cv2
import math
from roboflow import Roboflow
from motorControl import MotorControl

class VisionDetection:
    def __init__(self, motor_control):
        self.motor_control = motor_control

        # Camera FOV (in degrees)
        self.FOV_horizontal = 59
        self.FOV_vertical = 60

        # Known tennis ball diameter (in meters)
        self.TENNS_BALL_DIAMETER = 0.067  # meters

        # Focal length of the camera (in pixels)
        self.FOCAL_LENGTH = 680  # example value in pixels

        # Initialize Roboflow model
        rf = Roboflow(api_key="sUh6ewt2qLzcrOre9OCQ")
        project = rf.workspace().project("tennisball-mioo7")
        self.model = project.version("1").model

    def calculate_distance_to_ball(self, ball_width_in_pixels):
        return (self.TENNS_BALL_DIAMETER * self.FOCAL_LENGTH) / ball_width_in_pixels

    def calculate_angles(self, x, y, img_width, img_height):
        angle_x = (x - img_width / 2) * self.FOV_horizontal / img_width
        angle_y = (y - img_height / 2) * self.FOV_vertical / img_height
        return angle_x, angle_y

    def check_for_ball(self):
        cap = cv2.VideoCapture(0)
        ret, frame = cap.read()
        if not ret:
            return False

        img_height, img_width = frame.shape[:2]
        cv2.imwrite("frame.jpg", frame)
        results = self.model.predict("frame.jpg").json()

        if results['predictions']:
            print('found')
            for prediction in results['predictions']:
                x, y, width, height = prediction['x'], prediction['y'], prediction['width'], prediction['height']
                angle_x, angle_y = self.calculate_angles(x, y, img_width, img_height)
                distance_to_ball = self.calculate_distance_to_ball(width)

                self.motor_control.theta += angle_x
                return distance_to_ball, angle_x

        print('not found')
        return None, None

    def move_towards_ball(self, distance, angle):
        self.motor_control.rotate(angle)

        if distance > 1:
            self.motor_control.move_forward(1)
        else:
            self.motor_control.move_forward(distance)
            return True

        return False

    def rotate_and_check_for_ball(self, step_angle=30, max_rotation=360):
        total_rotation = 0
        reached = False
        while total_rotation < max_rotation:
            self.motor_control.rotate(step_angle)

            distance, angle = self.check_for_ball()
            if distance is not None:
                reached = self.move_towards_ball(distance, angle)
                if reached:
                    self.motor_control.return_to_start()
                    return True

            total_rotation += step_angle

        return False

    def search_for_ball(self):
        reached = False
        center_distance = 3.422

        distance, angle = self.check_for_ball()
        if distance is not None:
            while not reached:
                reached = self.move_towards_ball(distance, angle)
                if reached:
                    self.motor_control.return_to_start()
                    return True
                distance, angle = self.check_for_ball()

        self.motor_control.rotate(45)
        distance, angle = self.check_for_ball()
        if distance is not None:
            while not reached:
                reached = self.move_towards_ball(distance, angle)
                if reached:
                    self.motor_control.return_to_start()
                    return True
                distance, angle = self.check_for_ball()

        self.motor_control.move_to_point(center_distance, center_distance)
        if self.rotate_and_check_for_ball(step_angle=30, max_rotation=360):
            return True

        grid_points = [(1.37, 3.08), (4.11, 3.08), (4.11, 1.03), (1.37, 1.03)]
        for point in grid_points:
            self.motor_control.move_to_point(point[0], point[1])
            if self.rotate_and_check_for_ball(step_angle=30, max_rotation=360):
                return True

        return False
