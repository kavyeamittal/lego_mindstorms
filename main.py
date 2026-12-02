#!/usr/bin/env pybricks-micropython
from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, ColorSensor, GyroSensor, UltrasonicSensor
from pybricks.parameters import Button, Color, Port
from pybricks.tools import wait

ev3 = EV3Brick()
motor_left = Motor(Port.A)
motor_right = Motor(Port.D)
motor_us = Motor(Port.B)

colors_sensor = ColorSensor(Port.S1)
gyro_sensor = GyroSensor(Port.S2)
us_sensor = UltrasonicSensor(Port.S4)


class EnterButtonException(Exception):
    """Raised when Enter button pressed."""

    pass


def exception_on_enter_button() -> bool:
    if Button.CENTER in ev3.buttons.pressed():
        motor_left.stop()
        motor_right.stop()
        raise EnterButtonException()
    return False


def drive_forward(speed: int | float, abort_func: list[callable]) -> bool:
    """
    Drives forward at a given speed until an abort function returns True.
    returns True if the drive was completed, False if aborted (always False)
    """
    abort_func.append(exception_on_enter_button)

    while not any(func() for func in abort_func):
        motor_left.run(speed)
        motor_right.run(speed)

    motor_left.stop()
    motor_right.stop()
    return False  # Aborted


def drive_forward_distance(speed: int | float, distance: int | float, abort_func: list[callable]) -> bool:
    """
    Drives forward at a given speed for a specified distance (in degrees of wheel rotation).
    returns True if the drive was completed, False if aborted
    """
    start_angle_left = motor_left.angle()
    start_angle_right = motor_right.angle()

    def cond_distance() -> bool:
        distance_traveled = (motor_left.angle() - start_angle_left + motor_right.angle() - start_angle_right) / 2
        return abs(distance_traveled) >= abs(distance)

    return drive_forward(speed, abort_func + [cond_distance]) or cond_distance()


def drive_straight(speed: int | float, abort_func: list[callable]) -> bool:
    """
    Drives straight at a given speed, using the gyro sensor to correct for drift.
    returns True if the drive was completed, False if aborted (always False)
    """
    FACTOR = 2.0  # Adjust this value to fine-tune the correction factor
    abort_func.append(exception_on_enter_button)
    initial_angle = gyro_sensor.angle()

    while not any(func() for func in abort_func):
        correction = (gyro_sensor.angle() - initial_angle) * FACTOR
        motor_left.run(speed - correction)
        motor_right.run(speed + correction)

    motor_left.stop()
    motor_right.stop()
    return False  # Aborted


def drive_straight_distance(speed: int | float, distance: int | float, abort_func: list[callable]) -> bool:
    """
    Drives straight at a given speed for a specified distance (in degrees of wheel rotation),
    using the gyro sensor to correct for drift.
    returns True if the drive was completed, False if aborted
    """
    start_angle_left = motor_left.angle()
    start_angle_right = motor_right.angle()

    def cond_distance() -> bool:
        distance_traveled = (motor_left.angle() - start_angle_left + motor_right.angle() - start_angle_right) / 2
        return abs(distance_traveled) >= abs(distance)

    return drive_straight(speed, abort_func + [cond_distance]) or cond_distance()


def turn(speed: int | float, angle: int, abort_func: list[callable]) -> bool:
    """
    Turns the robot by a specified angle at a given speed.
    returns True if the turn was completed, False if aborted
    """
    abort_func.append(exception_on_enter_button)
    initial_angle = gyro_sensor.angle()
    target_angle = initial_angle + angle
    direction = 1 if angle > 0 else -1

    while not any(func() for func in abort_func):
        current_angle = gyro_sensor.angle()
        if (direction > 0 and current_angle >= target_angle) or (direction < 0 and current_angle <= target_angle):
            motor_left.stop()
            motor_right.stop()
            return True  # Turn completed

        motor_left.run(speed * direction)
        motor_right.run(-speed * direction)

    motor_left.stop()
    motor_right.stop()
    return False  # Turn aborted


# TODO: def turn_abs


def turn_adv(speed: int | float, angle: int, ratio: float, abort_func: list[callable]) -> bool:
    """
    Turns the robot by a specified angle at a given speed and ratio.
    param ratio: 0 turn backwards, 1 turn forwards, 0.5 turn in place
    returns True if the turn was completed, False if aborted
    """
    abort_func.append(exception_on_enter_button)
    initial_angle = gyro_sensor.angle()
    target_angle = initial_angle + angle
    direction = 1 if angle > 0 else -1

    while not any(func() for func in abort_func):
        current_angle = gyro_sensor.angle()
        if (direction > 0 and current_angle >= target_angle) or (direction < 0 and current_angle <= target_angle):
            motor_left.stop()
            motor_right.stop()
            return True  # Turn completed

        if direction < 0:  # turning left
            motor_left.run(-speed * (1 - ratio))
            motor_right.run(speed * ratio)
        else:  # turning right
            motor_left.run(speed * ratio)
            motor_right.run(-speed * (1 - ratio))

    motor_left.stop()
    motor_right.stop()
    return False  # Turn aborted


class Section:
    def run(self):
        ev3.screen.clear()
        ev3.screen.print(self.__class__.__name__)

    def __str__(self):
        return self.__class__.__name__


class Test(Section):
    def run(self):
        super().run()

        wait(500)
        raise EnterButtonException()


class LineFollow(Section):
    THRESH_LINE_LOST = 30  # 30
    THRESH_LINE = 50  # 60  # Threshold for line detection
    THRESH_ON_LINE = 66  # 74  # Threshold for being on the line

    def run(self):
        super().run()

        SPEED = 300
        SPEED_TURN = 300

        ANGLE_PEAK = 15
        ANGLE_ADJUST = 3
        ANGLE_FULL = 90

        last_turn = 1  # 1 right, -1 left

        while True:
            drive_forward(SPEED, [LineFollow.cond_lost_line])  # returns when line lost
            drive_forward_distance(SPEED, 50, [])  # drive a bit forward to avoid getting stuck on the line

            # peak first
            if not turn(SPEED_TURN, ANGLE_PEAK * last_turn, [LineFollow.cond_found_line]):
                turn(SPEED_TURN, ANGLE_ADJUST * last_turn, [LineFollow.cond_on_line])
                last_turn = 1
                continue
            if not turn(SPEED_TURN, -ANGLE_PEAK * last_turn, [LineFollow.cond_found_line]):
                continue

            # full other way
            if not turn(SPEED_TURN, -ANGLE_FULL * last_turn, [LineFollow.cond_found_line]):
                turn(SPEED_TURN, -ANGLE_ADJUST * last_turn, [LineFollow.cond_on_line])
                last_turn = -1
                continue

            # full back
            if not turn(SPEED_TURN, 180 * last_turn, [LineFollow.cond_found_line]):
                turn(SPEED_TURN, ANGLE_ADJUST * last_turn, [LineFollow.cond_on_line])
                last_turn = 1
                continue

            # center
            if not turn(SPEED_TURN, -ANGLE_FULL * last_turn, [LineFollow.cond_found_line]):
                turn(SPEED_TURN, -ANGLE_ADJUST * last_turn, [LineFollow.cond_on_line])
                continue

            drive_forward_distance(SPEED, 360, [LineFollow.cond_found_line])

    @staticmethod
    def cond_lost_line() -> bool:
        return colors_sensor.reflection() <= LineFollow.THRESH_LINE_LOST

    @staticmethod
    def cond_found_line() -> bool:
        return colors_sensor.reflection() > LineFollow.THRESH_LINE

    @staticmethod
    def cond_on_line() -> bool:
        return colors_sensor.reflection() >= LineFollow.THRESH_ON_LINE


class MoveCan(Section):
    def run(self):
        super().run()

        wait(1000)  # TODO


class Bridge(Section):
    def run(self):
        super().run()

        wait(1000)  # TODO


class FindColors(Section):
    def run(self):
        super().run()

        wait(1000)  # TODO


def print_menu(items: list[str], selected: int):
    ev3.screen.clear()
    for i, item in enumerate(items):
        if i == selected:
            ev3.screen.print("> " + str(item))
        else:
            ev3.screen.print("  " + str(item))
    wait(200)


def main():
    sections = [Test(), LineFollow(), MoveCan(), Bridge(), FindColors()]
    selected = 1

    while True:
        print_menu(sections, selected)

        while True:
            pressed_buttons = ev3.buttons.pressed()
            if Button.UP in pressed_buttons:
                selected = max(0, selected - 1)
                print_menu(sections, selected)
            elif Button.DOWN in pressed_buttons:
                selected = min(len(sections) - 1, selected + 1)
                print_menu(sections, selected)
            elif Button.CENTER in pressed_buttons:
                break

        wait(300)

        for i in range(selected, len(sections)):
            try:
                sections[i].run()
            except EnterButtonException:
                break


if __name__ == "__main__":
    main()
