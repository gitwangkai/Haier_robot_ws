import rclpy


def run_servo_control():
    from hair_arm_control.servo_control_node import main as servo_main
    servo_main()


def run_fisheye_bluetooth():
    from hair_arm_control.fisheye_bluetooth_node import main as fisheye_bluetooth_main
    fisheye_bluetooth_main()

def run_hand_fixing_operation():
    from hair_arm_control.web_view.handle_fixing_operation import main as hand_fixing_main
    hand_fixing_main()

def run_servo_status():
    from hair_arm_control.web_view.servo_status_node import main as servo_status_main
    servo_status_main()
