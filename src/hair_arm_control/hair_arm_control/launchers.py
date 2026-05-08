import rclpy


def run_fisheye_arm():
    from hair_arm_control.simulation_test import main as simulation_main
    simulation_main()

def run_servo_control():
    from hair_arm_control.servo_control_node import main as servo_main
    servo_main()

def run_fish_driver():
    from hair_arm_control.fish_driver_node import main as fish_driver_main
    fish_driver_main()

def run_fisheye_bluetooth():
    from hair_arm_control.fisheye_bluetooth_node import main as fisheye_bluetooth_main
    fisheye_bluetooth_main()

def run_hand_fixing_operation():
    from hair_arm_control.web_view.handle_fixing_operation import main as hand_fixing_main
    hand_fixing_main()

def run_dual_arm_control():
    from hair_arm_control.dual_arm_control_node import main as dual_arm_main
    dual_arm_main()

def run_servo_status():
    from hair_arm_control.web_view.servo_status_node import main as servo_status_main
    servo_status_main()
