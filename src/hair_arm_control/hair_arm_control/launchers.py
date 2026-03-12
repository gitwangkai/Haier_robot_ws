import rclpy

def run_motor_control():
    from hair_arm_control.motor_control_node import main as motor_main
    motor_main()

def run_pico_reader():
    from hair_arm_control.pico_reader_node import main as pico_main
    pico_main()

def run_example_control():
    from hair_arm_control.example_control_node import main as example_main
    example_main()

def run_fisheye_arm():
    from hair_arm_control.simulation_test import main as simulation_main
    simulation_main()

def run_servo_control():
    from hair_arm_control.servo_control_node import main as servo_main
    servo_main()

def run_hand_fixing_operation():
    from hair_arm_control.web_view.handle_fixing_operation import main as hand_fixing_main
    hand_fixing_main()