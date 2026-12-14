"""Same driver identity as the stock launcher, with the MIT tracking subscriber."""
import os
import sys
import time

sys.path.insert(0, os.environ['PIPERL_ROOT'])
import rclpy
from rclpy.executors import ExternalShutdownException
from scripts.task.servo_tracking.velocity_driver import VelocityDriver


if __name__ == '__main__':
    rclpy.init()
    driver = None
    try:
        driver = VelocityDriver()
        driver.start_hold_monitor()
        rclpy.spin(driver)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if driver is not None:
            driver.stop_hold_monitor()
            if driver.reference is not None and (driver.brake is None or
                    time.monotonic()-driver.brake_start < driver.brake.duration):
                driver.velocity_fault('驱动在跟踪或制动期间退出')
            if driver.independent_hold:
                print(f'MIT 静止保持补发次数={getattr(driver, "hold_refreshes", 0)}', flush=True)
            driver.destroy_node()
        rclpy.try_shutdown()
