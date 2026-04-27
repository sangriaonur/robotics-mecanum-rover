import sys
from robot_manager import *

# The robot_manager.py file should contain a function like this:
#
# import requests
#
# ROBOT_IP = "10.42.1.201" # Or your robot's IP
#
# def run_demo():
#     """Sends the command to run the demo sequence on the robot."""
#     try:
#         response = requests.get(f"http://{ROBOT_IP}:8080/mc_demo")
#         response.raise_for_status() # Raise an exception for bad status codes
#         print("Demo command sent successfully.")
#         return response.json()
#     except requests.exceptions.RequestException as e:
#         print(f"Error sending demo command: {e}")
#         return None
#
# (and other functions like move_forward, etc.)

def graceful_exit():
    print("")
    sys.exit()

while True:
    choice = input("Enter choice (1 for demo, 2,4,6,8 for move, 7,9 for rotate, 5 for manager, 0 to exit): ")
    if choice == "1":
        print("Starting demo run...")
        run_demo()
    elif choice == "2":
        dist = input("Enter dist in cm: ")
        if dist == "":
            dist = "30.48"
        print(f"Moving backward {dist} cm.")
        move_backward(2, dist)
    elif choice == "8":
        dist = input("Enter dist in cm: ")
        if dist == "":
            dist = "30.48"
        print(f"Moving forward {dist} cm.")
        move_forward(2, dist)
    elif choice == "4":
        dist = input("Enter dist in cm: ")
        if dist == "":
            dist = "30.48"
        print(f"Moving left {dist} cm.")
        move_left(2, dist)
    elif choice == "6":
        dist = input("Enter dist in cm: ")
        if dist == "":
            dist = "30.48"
        print(f"Moving right {dist} cm.")
        move_right(2, dist)
    elif choice == "7" or choice == "9":
        angle = input("Enter -180 <> 180: ")
        if choice == "7" and angle == "":
            angle = "-85.5"
        elif choice == "7" and angle and int(angle) > 0:
            angle = str(-1 * int(angle))
        if choice == "9" and angle == "":
            angle = "85.5"
        rotate(angle)
        print(f"Angle = {angle}")
    elif choice == "5":
        robomanager()
    elif choice == "0":
        graceful_exit()
    else:
        print("please enter (1, 2, 4, 5, 6, 7, 8, 9; 0 to exit)")
        continue
