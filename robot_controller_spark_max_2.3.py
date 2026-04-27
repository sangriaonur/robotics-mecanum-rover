
#!/usr/bin/env python3
""" Class Library for the Motor Controller """

import configparser
import math
import os
import statistics
import sys
import numpy as np
import pandas as pd

from DistanceSensor_TCP import DistanceSensor

from datetime import datetime
from flask import Flask, jsonify
from flask import request
from smbus import SMBus
from time import sleep
import time
import RPi.GPIO as GPIO

import pigpio
import threading
from picamera2 import Picamera2
from picamera2.devices.imx500 import IMX500, NetworkIntrinsics

# --- Camera Configuration ---
# NOTE: Pi 5 has 2 CSI ports (2 cameras max natively).
# For all 4 cameras, an Arducam 4-Camera Multiplexer HAT is required,
# which exposes cameras as indices 0-3 in software.
CAMERA_POSITIONS = {0: "front", 1: "right", 2: "rear", 3: "left"}
CAMERA_MODEL_PATH = "/usr/share/imx500-models/imx500_network_ssd_mobilenetv2_fpnlite_320x320_pp.rpk"
DETECTION_THRESHOLD = 0.55
CAMERA_COUNT = 4
CAMERA_OBSTACLE_AREA_THRESHOLD = 0.04   # bbox area > 4% of frame = obstacle
CAMERA_ALIGN_CENTER_TOLERANCE  = 0.10   # ±10% of frame center = "aligned"
CAMERA_APPROACH_TARGET_AREA    = 0.12   # bbox area ~12% = "arrived at checkpoint"

# --- Hardware and Global Setup ---
TRIG = 14
ECHO = 15
GPIO.setmode(GPIO.BCM)
GPIO.setup(TRIG, GPIO.OUT)
GPIO.setup(ECHO, GPIO.IN)

pwm_pins = [13, 12, 18, 19] # FL, FR, RL, RR
frequency = 100
global motorstop
motorstop = False

pi = pigpio.pi()
if not pi.connected:
    print("CRITICAL ERROR: Pigpio not connected! Run 'sudo pigpiod'. Exiting.")
    sys.exit()
print("Pigpio connected successfully.")

for pwm_pin in pwm_pins:
    pi.set_PWM_frequency(pwm_pin, frequency)

config = configparser.ConfigParser()
try:
    if not os.path.exists('config_robot_controller.ini'):
        print("WARNING: config_robot_controller.ini not found! Using default values.")
        angle_goal = 2.0
        rPi_ip = '0.0.0.0'
    else:
        config.read('config_robot_controller.ini')
        angle_goal = config.getfloat('robot', 'angle_goal', fallback=2.0)
        rPi_ip = config.get('raspberry_pi', 'rPi_IP', fallback='0.0.0.0')
except configparser.Error as e:
    print(f"Error reading config file: {e}. Using default values.")
    angle_goal = 2.0
    rPi_ip = '0.0.0.0'

try:
    i2cbus = SMBus(1)
    print("I2C bus initialized. Giving 5s for NavX calibration...")
    sleep(5)
except Exception as e:
    print(f"WARNING: Error initializing I2C bus: {e}. NavX functions may fail.")
    i2cbus = None

ref_heading = 0.0 # Global, set by _zero_yaw()
ref_offset = 0.0  # Global, set by _zero_yaw()

encoder1_pin = 17
encoder1_count = 0

def rising_edge_callback(gpio, level, tick):
    global encoder1_count
    encoder1_count += 1
    # print(f"DEBUG: rising_edge_callback - encoder1_count is now: {encoder1_count}") # Keep commented for performance

pi.set_mode(encoder1_pin, pigpio.INPUT)
cb = pi.callback(encoder1_pin, pigpio.RISING_EDGE, rising_edge_callback)
print(f"Encoder callback set up on GPIO {encoder1_pin}.")

encoder_black_fw_ticks_per_cm = 1350
encoder_black_bw_ticks_per_cm = 1350

speed_cal_black_fw_fl = 1.0; speed_cal_black_fw_fr = 1.0
speed_cal_black_fw_rl = 1.0; speed_cal_black_fw_rr = 1.0
speed_cal_black_bw_fl = 1.0; speed_cal_black_bw_fr = 1.0
speed_cal_black_bw_rl = 1.0; speed_cal_black_bw_rr = 1.0

def _get_yaw():
    if i2cbus is None: return 0.0
    yaw_lsb, yaw_msb, yaw_degrees, retries = 0,0,0.0,0; valid_results = False
    while not valid_results and retries < 3:
        try:
            i2cbus.write_byte_data(0x32,0x16,1); sleep(0.00001)
            yaw_lsb = i2cbus.read_byte_data(0x32,0x16); sleep(0.00001)
            i2cbus.write_byte_data(0x32,0x17,1); sleep(0.00001)
            yaw_msb = i2cbus.read_byte_data(0x32,0x17); sleep(0.01)
            yaw_degrees = (256 * yaw_msb + yaw_lsb)/100
            if yaw_degrees > 180: yaw_degrees = ((256 * (yaw_msb-128) + yaw_lsb) - 32768)/100
            if abs(yaw_degrees) > 180: print(f"ERROR: navx_yaw out of range: {yaw_degrees:.2f}"); retries+=1; sleep(0.05)
            else: valid_results = True
        except OSError as e: print(f"I2C Error in _get_yaw: {e}"); retries+=1; sleep(0.1)
    if not valid_results: print("Failed to get valid yaw after retries."); return 0.0
    return yaw_degrees

def _zero_yaw() -> tuple:
    global ref_heading, ref_offset
    ref_heading = _get_yaw(); ref_offset = 180 - abs(ref_heading)
    return ref_heading, ref_offset, 0.0 # ref_current_heading was 0.0 and unused by _current_yaw

def _current_yaw(current_ref_h_param, current_ref_o_param) -> float:
    new_heading = 0.0; navx_yaw = _get_yaw(); sleep(0.005)
    if current_ref_h_param >= 0:
        if (current_ref_h_param <= navx_yaw <= 180): new_heading = navx_yaw - current_ref_h_param
        elif (-180 <= navx_yaw < (-current_ref_o_param)): new_heading = current_ref_o_param + 180 + navx_yaw
        elif (-current_ref_o_param <= navx_yaw < 0): new_heading = (current_ref_o_param + navx_yaw) - 180
        elif (0 <= navx_yaw < current_ref_h_param): new_heading = navx_yaw - current_ref_h_param
        else: pass
    else:
        if (current_ref_h_param <= navx_yaw <= 0): new_heading = navx_yaw - current_ref_h_param
        elif (0 < navx_yaw < current_ref_o_param): new_heading = navx_yaw + (180 - current_ref_o_param)
        elif (current_ref_o_param <= navx_yaw <= 180): new_heading = (navx_yaw - current_ref_o_param) - 180
        elif (-180 <= navx_yaw < current_ref_h_param): new_heading = navx_yaw - current_ref_h_param
        else: pass
    return new_heading

def _get_pid_adjustment(pid_ref_h_param, pid_ref_o_param):
    max_err = 5.0; max_adj = 2.5; p_w = 0.8; i_w = 0.2
    err = _current_yaw(pid_ref_h_param, pid_ref_o_param)
    direction = 1 if err <= 0.0 else -1
    err_clamped = max(-max_err, min(max_err, err)); norm_err = abs(err_clamped / max_err) if max_err != 0 else 0.0
    p_val_term = norm_err / 2.0; i_val_term = norm_err
    pid_effect = p_w * p_val_term + i_w * i_val_term; pid_adj_final = direction * pid_effect * max_adj
    return pid_adj_final

def measure_distance():
    GPIO.output(TRIG, True); time.sleep(0.00001); GPIO.output(TRIG, False)
    start_time, end_time = time.time(), time.time(); timeout_limit = 0.1
    timeout_check_start = time.time()
    while GPIO.input(ECHO) == 0:
        start_time = time.time()
        if start_time - timeout_check_start > timeout_limit: return 99999
    timeout_check_end = time.time()
    while GPIO.input(ECHO) == 1:
        end_time = time.time()
        if end_time - timeout_check_end > timeout_limit: return 99999
    duration = end_time - start_time; distance = round(duration * 17150, 2)
    return distance

class Motor():
    def __init__(self, motor_pins_cfg = None): pass

    def set_motor_speeds(self, speeds = [0,0,0,0]):
        motor_pwm_values = [39] * 4
        for i in range(4):
            speed_val = round(float(speeds[i])); speed_val = max(-4, min(4, speed_val))
            if speed_val == 0: motor_pwm_values[i] = 39
            elif speed_val > 0: motor_pwm_values[i] = 39 + speed_val
            else: motor_pwm_values[i] = 38 + speed_val
        try:
            for i in range(len(pwm_pins)): pi.set_PWM_dutycycle(pwm_pins[i], motor_pwm_values[i])
        except Exception as e: print(f"CRITICAL ERROR in set_motor_speeds: {e}"); self.emergency_raw_stop()

    def mstop(self):
        print("DEBUG: mstop CALLED"); global motorstop; motorstop = True
        try:
            for pin in pwm_pins: pi.set_PWM_dutycycle(pin, 38)
        except Exception as e: print(f"CRITICAL ERROR in mstop: {e}"); self.emergency_raw_stop()
        sleep(0.1)

    def stop(self):
        print("DEBUG: stop CALLED"); global encoder1_count
        try:
            for pin in pwm_pins: pi.set_PWM_dutycycle(pin, 38)
        except Exception as e: print(f"CRITICAL ERROR in stop: {e}"); self.emergency_raw_stop()
        encoder1_count = 0; print(f"DEBUG: stop - encoder1_count reset to {encoder1_count}"); sleep(0.1)

    def emergency_raw_stop(self):
        print("CRITICAL DEBUG: emergency_raw_stop CALLED")
        try:
            for pin in pwm_pins: pi.set_PWM_dutycycle(pin, 0)
        except Exception as e: print(f"CRITICAL ERROR in emergency_raw_stop: {e}")

    def _camera_obstacle_check(self, cam_id: int, label_filter: str = None) -> bool:
        """Check whether *cam_id* sees an obstacle and handle stop/wait/resume.

        Mirrors the ultrasonic stop-wait-5s pattern in move_fw.
        Returns True  → obstacle persisted; caller should set motorstop = True.
        Returns False → path cleared; caller may resume movement.
        """
        global motorstop
        if camera_system.is_path_clear(cam_id):
            return False  # nothing blocking
        position = CAMERA_POSITIONS.get(cam_id, str(cam_id))
        print(f"DEBUG: Camera {cam_id} ({position}) obstacle detected! Stopping motors.")
        try:
            for pin in pwm_pins: pi.set_PWM_dutycycle(pin, 38)
        except Exception as e:
            print(f"CRITICAL ERROR stopping motors in _camera_obstacle_check: {e}")
            self.mstop()
            return True
        detected_at = time.time()
        while time.time() - detected_at < 5.0:
            if camera_system.is_path_clear(cam_id):
                print(f"DEBUG: Camera {cam_id} ({position}) path cleared after "
                      f"{time.time() - detected_at:.1f}s. Resuming.")
                return False
            time.sleep(0.2)
        print(f"DEBUG: Camera {cam_id} ({position}) obstacle persisted for 5s. Halting.")
        motorstop = True
        return True

    def move_fw(self, mc_move_speed=3, mc_move_dist=10):
        global encoder1_count, motorstop, ref_heading, ref_offset
        print(f"DEBUG: move_fw START. Dist: {mc_move_dist}cm, Speed: {mc_move_speed}")
        motorstop = False; encoder1_count = 0
        
        # _zero_yaw() sets global ref_heading and ref_offset used by _get_pid_adjustment
        _zero_yaw() 

        if mc_move_dist <= 0: print("DEBUG: move_fw - Dist is zero/negative."); self.stop(); return 0
        encoder_ticks_target = int(abs(mc_move_dist) * encoder_black_fw_ticks_per_cm)
        if encoder_ticks_target == 0 and mc_move_dist > 0: encoder_ticks_target = 1
        print(f"DEBUG: move_fw - Target Ticks: {encoder_ticks_target}. Initial Encoder: {encoder1_count}")

        current_ramp_speed = 1.0; speed_normal_setting = float(abs(mc_move_speed))
        pid_adjustment = 0.0; pid_array = []; loop_iter_count = 0
        actual_wheel_speeds_log = [0,0,0,0] # For end print

        while encoder1_count < encoder_ticks_target and not motorstop:
            loop_iter_count += 1
            if loop_iter_count > 20000 and encoder_ticks_target > 100: # Safety break
                print(f"CRITICAL DEBUG: move_fw RUNAWAY LOOP ({loop_iter_count})! Forcing mstop."); self.mstop(); break
            
            # 1. Ramping logic
            ramp_interval = encoder_black_fw_ticks_per_cm
            if encoder_ticks_target < 4 * ramp_interval: current_ramp_speed = 1.0
            elif encoder1_count < 1 * ramp_interval: current_ramp_speed = 1.0
            elif encoder1_count > (encoder_ticks_target - 10 * ramp_interval) and (encoder_ticks_target > 10 * ramp_interval): current_ramp_speed = 1.0
            elif encoder1_count < 2 * ramp_interval:
                if speed_normal_setting >= 2.0: current_ramp_speed = 2.0
            elif encoder1_count > (encoder_ticks_target - 20 * ramp_interval) and (encoder_ticks_target > 20 * ramp_interval):
                if speed_normal_setting >= 2.0: current_ramp_speed = 2.0
            elif encoder1_count < 3 * ramp_interval:
                if speed_normal_setting >= 3.0: current_ramp_speed = 3.0
            elif encoder1_count > (encoder_ticks_target - 30 * ramp_interval) and (encoder_ticks_target > 30 * ramp_interval):
                if speed_normal_setting >= 3.0: current_ramp_speed = 3.0
            elif encoder1_count < 4 * ramp_interval:
                if speed_normal_setting >= 4.0: current_ramp_speed = 4.0
            elif encoder1_count > (encoder_ticks_target - 40 * ramp_interval) and (encoder_ticks_target > 40 * ramp_interval):
                if speed_normal_setting >= 4.0: current_ramp_speed = 4.0
            else: current_ramp_speed = speed_normal_setting
            
            # 2. Calculate wheel speeds
            fl = (current_ramp_speed*speed_cal_black_fw_fl + pid_adjustment); fr = (current_ramp_speed*speed_cal_black_fw_fr - pid_adjustment)
            rl = (current_ramp_speed*speed_cal_black_fw_rl + pid_adjustment); rr = (current_ramp_speed*speed_cal_black_fw_rr - pid_adjustment)
            actual_wheel_speeds_log = [fl, fr, rl, rr]
            
            # 3. Set motor speeds
            self.set_motor_speeds(actual_wheel_speeds_log)
            
            # 4. PID adjustment (for next iteration)
            pid_adjustment = _get_pid_adjustment(ref_heading, ref_offset) # Uses global ref_heading/offset
            pid_array.append(pid_adjustment)
            
            # 5. Ultrasonic Sensor Check and Handling
            current_distance = measure_distance()
            if current_distance < 70:
                print(f"DEBUG: Obstacle detected at {current_distance:.2f}cm! Stopping and waiting.")
                try: # Command all motors to STOP
                    for pin_idx in range(len(pwm_pins)): pi.set_PWM_dutycycle(pwm_pins[pin_idx], 38)
                except Exception as e: print(f"CRITICAL ERROR setting PWM to stop in obstacle check: {e}"); self.mstop(); break
                
                obstacle_detected_at = time.time(); obstacle_cleared = False
                while time.time() - obstacle_detected_at < 5.0: # 5 second window
                    dist_while_waiting = measure_distance()
                    if dist_while_waiting >= 70:
                        print(f"DEBUG: Object removed after {time.time() - obstacle_detected_at:.1f}s. Resuming path.")
                        obstacle_cleared = True; pid_adjustment = 0.0 # IMPORTANT: Reset PID
                        break 
                    time.sleep(0.2) 
                if not obstacle_cleared:
                    print(f"DEBUG: Object still present after 5s. motorstop = True."); motorstop = True
            
            # 6. Front camera obstacle check (every 3rd iteration; camera updates at ~30 fps)
            if not motorstop and loop_iter_count % 3 == 0:
                if self._camera_obstacle_check(0):
                    break  # motorstop already set inside helper

            if loop_iter_count % 20 == 0 or loop_iter_count == 1 : # Less frequent debug print
                 print(f"DEBUG: move_fw loop - Iter: {loop_iter_count}, Enc: {encoder1_count}/{encoder_ticks_target}, RS: {current_ramp_speed:.1f}, PID: {pid_adjustment:.2f}, MS: {motorstop}")

            time.sleep(0.002) # Small sleep to help pigpio callbacks

        final_encoder_count = encoder1_count
        self.stop() # Stop motors and reset encoder1_count for the next command
        covered_dist_cm = final_encoder_count / encoder_black_fw_ticks_per_cm if encoder_black_fw_ticks_per_cm != 0 else 0
        print(f"DEBUG: move_fw FINISHED. Covered approx {covered_dist_cm:.2f} cm. Final Encoder: {final_encoder_count}.")
        print(f"in RC/move_fw: pid performance: {pid_array if pid_array else 'N/A'}")
        print(f"in RC/move_fw: moved forward: encoder count = {final_encoder_count} ticks to go dist = {mc_move_dist} cm")
        print(f"in RC/move_fw: moved forward: speeds at end = {actual_wheel_speeds_log} speed_normal = {speed_normal_setting}")
        return final_encoder_count

    def move_bw(self, mc_move_speed=3, mc_move_dist=10): # Restored to be like move_fw
        global encoder1_count, motorstop, ref_heading, ref_offset
        print(f"DEBUG: move_bw START. Dist: {mc_move_dist}cm, Speed: {mc_move_speed}")
        motorstop = False
        encoder1_count = 0 # Reset encoder for this specific backward movement

        _zero_yaw() # Set NavX reference for PID

        if mc_move_dist <= 0: print("DEBUG: move_bw - Dist is zero/negative."); self.stop(); return 0
        encoder_ticks_target = int(abs(mc_move_dist) * encoder_black_bw_ticks_per_cm) # Use BW ticks
        if encoder_ticks_target == 0 and mc_move_dist > 0: encoder_ticks_target = 1
        print(f"DEBUG: move_bw - Target Ticks: {encoder_ticks_target}. Initial Encoder: {encoder1_count}")

        # Original move_bw used a fixed speed=2 and no ramping.
        # To make it accurate like move_fw, we should use mc_move_speed and potentially ramping if desired.
        # For now, using mc_move_speed directly without ramping to match original's simplicity for speed setting.
        current_speed_factor = float(abs(mc_move_speed))
        # Clamp speed factor if necessary, e.g., max -4 for set_motor_speeds
        current_speed_factor = max(1, min(4, current_speed_factor))


        pid_adjustment = 0.0; pid_array = []; loop_iter_count = 0
        actual_wheel_speeds_log = [0,0,0,0]

        while encoder1_count < encoder_ticks_target and not motorstop:
            loop_iter_count += 1
            if loop_iter_count > 20000 and encoder_ticks_target > 100: # Safety break
                print(f"CRITICAL DEBUG: move_bw RUNAWAY LOOP ({loop_iter_count})! Forcing mstop."); self.mstop(); break

            # No ramping in original move_bw, use current_speed_factor
            fl = -(current_speed_factor * speed_cal_black_bw_fl - pid_adjustment) # Negative for backward
            fr = -(current_speed_factor * speed_cal_black_bw_fr + pid_adjustment)
            rl = -(current_speed_factor * speed_cal_black_bw_rl - pid_adjustment)
            rr = -(current_speed_factor * speed_cal_black_bw_rr + pid_adjustment)
            actual_wheel_speeds_log = [fl,fr,rl,rr]
            self.set_motor_speeds(actual_wheel_speeds_log)

            pid_adjustment = _get_pid_adjustment(ref_heading, ref_offset)
            pid_array.append(pid_adjustment)

            # Rear camera obstacle check (cam_id=2, every 3rd iteration)
            if not motorstop and loop_iter_count % 3 == 0:
                if self._camera_obstacle_check(2):
                    break

            if loop_iter_count % 20 == 0 or loop_iter_count == 1:
                 print(f"DEBUG: move_bw loop - Iter: {loop_iter_count}, Enc: {encoder1_count}/{encoder_ticks_target}, SpeedFactor: {current_speed_factor}, PID: {pid_adjustment:.2f}, MS: {motorstop}")
            time.sleep(0.002) # Consistent sleep

        final_encoder_count = encoder1_count
        self.stop()
        covered_dist_cm = final_encoder_count / encoder_black_bw_ticks_per_cm if encoder_black_bw_ticks_per_cm != 0 else 0
        print(f"DEBUG: move_bw FINISHED. Covered approx {covered_dist_cm:.2f} cm. Final Encoder: {final_encoder_count}.")
        print(f"in RC/move_bw: pid performance: {pid_array if pid_array else 'N/A'}")
        print(f"moved backward: encoder count = {final_encoder_count} ticks to go dist = {mc_move_dist} cm")
        return final_encoder_count

    def rotate(self, mc_rotate_angle=0.0): # Restored from user's first script
        global motorstop, ref_heading, ref_offset
        print(f"DEBUG: rotate START. Target Angle: {mc_rotate_angle}")
        motorstop = False
        
        # Pass the specific ref_heading and ref_offset from this movement's _zero_yaw to _current_yaw
        local_rh, local_ro, _ = _zero_yaw()
        print(f"DEBUG: rotate - NavX zeroed. LocalRH: {local_rh:.2f}, LocalRO: {local_ro:.2f}")

        mc_rotate_angle_float = float(mc_rotate_angle)
        current_rotation_speed_factor = 1.0 if abs(mc_rotate_angle_float) < 7.0 else 2.0

        if abs(mc_rotate_angle_float) > 180:
            print(f"Error: Rotation Angle out of range = {mc_rotate_angle_float}"); self.stop(); return False

        rotate_dir = 1 if mc_rotate_angle_float >= 0 else -1
        # Original print: print(f"IN RC/rotate: rotate_direction ={rotate_dir}")

        # Motor speed setting from original logic
        if rotate_dir == 1: # Clockwise
            fl = +(current_rotation_speed_factor * speed_cal_black_fw_fl)
            fr = -(current_rotation_speed_factor * speed_cal_black_bw_fr)
            rl = +(current_rotation_speed_factor * speed_cal_black_fw_rl)
            rr = -(current_rotation_speed_factor * speed_cal_black_bw_rr)
        else: # Counter-clockwise (rotate_dir == -1)
            fl = (rotate_dir * current_rotation_speed_factor * speed_cal_black_bw_fl)
            fr = -(rotate_dir * current_rotation_speed_factor * speed_cal_black_fw_fr)
            rl = (rotate_dir * current_rotation_speed_factor * speed_cal_black_bw_rl)
            rr = -(rotate_dir * current_rotation_speed_factor * speed_cal_black_fw_rr)
        
        current_wheel_speeds = [fl, fr, rl, rr]
        self.set_motor_speeds(current_wheel_speeds); sleep(0.1) # Original sleep

        loop_iter_count = 0; max_rotation_loops = 600 # Approx 12s with 0.02s sleep
        
        current_angle_reading = _current_yaw(local_rh, local_ro)
        # Original print: print(f"IN RC/rotate: Yaw at start = {current_angle_reading}, Target = {mc_rotate_angle_float}")

        # Original angle checking loop structure
        while not motorstop and loop_iter_count < max_rotation_loops:
            loop_iter_count +=1
            current_angle_reading = _current_yaw(local_rh, local_ro)
            
            # Original print: print(f"IN RC/rotate: *** {current_angle_reading:.2f} vs {mc_rotate_angle_float:.2f}")
            if loop_iter_count % 20 == 0 or loop_iter_count == 1: # Less verbose debug
                 print(f"DEBUG: rotate loop - Iter: {loop_iter_count}, CurrentAngle: {current_angle_reading:.2f}, Target: {mc_rotate_angle_float:.2f}, MS: {motorstop}")

            target_met_condition = False
            if mc_rotate_angle_float >= 0: # Target is positive or zero
                # Original: while (-0.02 < rotation) and (rotation < mc_rotate_angle_float):
                if not ((-0.02 < current_angle_reading) and (current_angle_reading < mc_rotate_angle_float)):
                    # Loop condition is no longer true, means we might have reached or passed target, or went wrong way
                    if current_angle_reading >= mc_rotate_angle_float: target_met_condition = True
                    else: print(f"DEBUG: Rotate positive overshoot/undershoot? Current: {current_angle_reading:.2f} Target: {mc_rotate_angle_float:.2f}"); target_met_condition = True # Break if not in narrow band
            else: # Target is negative
                # Original: while (0.02 > rotation) and (rotation > mc_rotate_angle_float):
                if not ((0.02 > current_angle_reading) and (current_angle_reading > mc_rotate_angle_float)):
                    if current_angle_reading <= mc_rotate_angle_float: target_met_condition = True
                    else: print(f"DEBUG: Rotate negative overshoot/undershoot? Current: {current_angle_reading:.2f} Target: {mc_rotate_angle_float:.2f}"); target_met_condition = True # Break

            if target_met_condition:
                print(f"DEBUG: Rotate target met condition. Current: {current_angle_reading:.2f} Target: {mc_rotate_angle_float:.2f}")
                break
            
            time.sleep(0.02) # Small sleep to allow NavX to update (original loop had no sleep here)

        if loop_iter_count >= max_rotation_loops: print(f"DEBUG: Rotate - Max loops reached.")
        if motorstop: print("DEBUG: Rotate - Interrupted by motorstop.")
            
        final_angle_reading = _current_yaw(local_rh, local_ro)
        print(f"IN RC/rotate: ..yaw at end = {final_angle_reading:.2f} / target was {mc_rotate_angle_float:.2f}")
        self.stop(); return True

    def move_left(self, mc_move_speed=3, mc_move_dist=5): # Restored from user's first script
        global encoder1_count, motorstop, ref_heading, ref_offset
        print(f"DEBUG: move_left START. Dist: {mc_move_dist}cm, Speed: {mc_move_speed}")
        motorstop = False
        # Per original, NO encoder1_count = 0 at start of move_left/right.
        # This means distance is cumulative unless a self.stop() (which resets encoder1_count)
        # was called by the *previous* command. This is unusual for discrete distance commands.
        # If this causes issues, consider adding encoder1_count = 0 here.

        lr_fixed_speed = 2.0 # Original used fixed speed = 2
        if mc_move_dist < 3: mc_move_dist = 0.25 # Original thresholding
        encoder_ticks_target = int(abs(mc_move_dist) * encoder_black_fw_ticks_per_cm) # fw_ticks in original
        if encoder_ticks_target == 0 and mc_move_dist > 0: encoder_ticks_target = 1

        _zero_yaw() # Sets global ref_heading, ref_offset

        pid_array = []; pid_adjustment = 0.0; loop_iter_count = 0
        # actual_wheel_speeds_log = [0,0,0,0] # Not in original move_left logs
        # achieved_ticks_this_iter = encoder1_count # Use encoder1_count directly

        print(f"DEBUG: move_left - Target Ticks: {encoder_ticks_target} (Note: enc_count NOT reset at func start)")

        while encoder1_count < encoder_ticks_target and not motorstop:
            loop_iter_count +=1
            if loop_iter_count > 10000 and encoder_ticks_target > 0: # Safety break
                print(f"CRITICAL DEBUG: move_left RUNAWAY LOOP! Forcing mstop."); self.mstop(); break
            
            # Motor speed combinations for Mecanum/Omni left strafe from original:
            fl = -(lr_fixed_speed * speed_cal_black_bw_fl - pid_adjustment)
            fr = +(lr_fixed_speed * speed_cal_black_fw_fr - pid_adjustment) 
            rl = +(lr_fixed_speed * speed_cal_black_fw_rl + pid_adjustment) 
            rr = -(lr_fixed_speed * speed_cal_black_bw_rr + pid_adjustment)
            self.set_motor_speeds([fl, fr, rl, rr])

            pid_adjustment = _get_pid_adjustment(ref_heading, ref_offset)
            pid_array.append(pid_adjustment)

            # Left camera obstacle check (cam_id=3, every 3rd iteration)
            if not motorstop and loop_iter_count % 3 == 0:
                if self._camera_obstacle_check(3):
                    break

            if loop_iter_count % 10 == 0 or loop_iter_count == 1:
                print(f"DEBUG: move_left loop - Enc: {encoder1_count}/{encoder_ticks_target}, Speed: {lr_fixed_speed}, PID: {pid_adjustment:.2f}, MS: {motorstop}")
            time.sleep(0.002) # Consistent sleep

        final_encoder_count = encoder1_count
        self.stop() # This WILL reset encoder1_count for the next command
        print(f"in RC/move_left: pid performance: {pid_array if pid_array else 'N/A'}")
        print(f"In RC/move_left: moved left: encoder count = {final_encoder_count} ticks to go dist = {mc_move_dist} cm")
        return final_encoder_count

    def move_right(self, mc_move_speed=3, mc_move_dist=5): # Restored from user's first script
        global encoder1_count, motorstop, ref_heading, ref_offset
        print(f"DEBUG: move_right START. Dist: {mc_move_dist}cm, Speed: {mc_move_speed}")
        motorstop = False
        # Per original, NO encoder1_count = 0 at start of move_left/right.

        lr_fixed_speed = 2.0 # Original used fixed speed = 2
        if mc_move_dist < 3: mc_move_dist = 0.25
        encoder_ticks_target = int(abs(mc_move_dist) * encoder_black_fw_ticks_per_cm)
        if encoder_ticks_target == 0 and mc_move_dist > 0: encoder_ticks_target = 1

        _zero_yaw()

        pid_array = []; pid_adjustment = 0.0; loop_iter_count = 0
        # actual_wheel_speeds_log = [0,0,0,0]
        # achieved_ticks_this_iter = encoder1_count

        print(f"DEBUG: move_right - Target Ticks: {encoder_ticks_target} (Note: enc_count NOT reset at func start)")

        while encoder1_count < encoder_ticks_target and not motorstop:
            loop_iter_count +=1
            if loop_iter_count > 10000 and encoder_ticks_target > 0: # Safety break
                print(f"CRITICAL DEBUG: move_right RUNAWAY LOOP! Forcing mstop."); self.mstop(); break

            # Motor speed combinations for Mecanum/Omni right strafe from original:
            # These used specific multipliers different from simple strafe.
            # Original did not use speed_cal factors here, but applied multipliers to 'speed' (lr_fixed_speed)
            fl = +(1.05 * lr_fixed_speed + pid_adjustment)
            fr = -(1.10 * lr_fixed_speed + pid_adjustment)
            rl = -(1.00 * lr_fixed_speed - pid_adjustment)
            rr = +(1.50 * lr_fixed_speed - pid_adjustment)
            self.set_motor_speeds([fl, fr, rl, rr])

            pid_adjustment = _get_pid_adjustment(ref_heading, ref_offset)
            pid_array.append(pid_adjustment)

            # Right camera obstacle check (cam_id=1, every 3rd iteration)
            if not motorstop and loop_iter_count % 3 == 0:
                if self._camera_obstacle_check(1):
                    break

            if loop_iter_count % 10 == 0 or loop_iter_count == 1:
                print(f"DEBUG: move_right loop - Enc: {encoder1_count}/{encoder_ticks_target}, Speed: {lr_fixed_speed}, PID: {pid_adjustment:.2f}, MS: {motorstop}")
            time.sleep(0.002) # Consistent sleep

        final_encoder_count = encoder1_count
        self.stop() # Resets encoder1_count
        print(f"In RC/move_right: moved right: encoder count = {final_encoder_count} ticks to go dist = {mc_move_dist} cm")
        print(f"in RC/move_right: pid performance: {pid_array if pid_array else 'N/A'}")
        return final_encoder_count

    def graceful_exit(self):
        print("DEBUG: graceful_exit CALLED"); self.mstop(); sleep(0.2); self.emergency_raw_stop(); sleep(0.1)
        try: camera_system.stop()
        except Exception as e: print(f"DEBUG: camera_system stop error: {e}")
        if cb:
            try: cb.cancel(); print("DEBUG: Encoder callback cancelled.")
            except Exception as e: print(f"DEBUG Error cancelling cb: {e}")
        try: GPIO.cleanup([TRIG, ECHO]); print("DEBUG: Ultrasonic GPIOs cleaned.")
        except Exception as e: print(f"DEBUG GPIO cleanup note: {e}")
        if pi and pi.connected: pi.stop(); print("DEBUG: Disconnected from pigpio.")
        print("DEBUG: graceful_exit completed.")
    
    def get_best_location(self, cs) -> int:
        """Return the camera ID (0–3) that has the most prominent detection.

        *cs* kept for API compatibility (was intended for a TCP distance-sensor
        set; camera-based detection is used instead).
        Falls back to camera 0 (front) when nothing is detected.
        """
        best_cam = 0
        best_area = 0.0
        for cam_id in range(CAMERA_COUNT):
            area = camera_system.get_obstacle_proximity(cam_id)
            if area > best_area:
                best_area = area
                best_cam = cam_id
        print(f"in RC/get_best_location: best camera = {best_cam} ({CAMERA_POSITIONS[best_cam]}), area = {best_area:.4f}")
        return best_cam

    def get_robot_direction(self, dsmac='None') -> str:
        """Infer movement direction by comparing detection prominence across cameras.

        Compares front vs rear and left vs right camera proximity values to
        determine which direction has the most visual activity (e.g. the robot
        is approaching something on that side).
        *dsmac* kept for API compatibility.
        """
        front = camera_system.get_obstacle_proximity(0)
        right = camera_system.get_obstacle_proximity(1)
        rear  = camera_system.get_obstacle_proximity(2)
        left  = camera_system.get_obstacle_proximity(3)
        print(f"in RC/get_robot_direction: F={front:.3f} R={right:.3f} B={rear:.3f} L={left:.3f}")
        lr_diff = left - right
        fb_diff = front - rear
        threshold = 0.02  # minimum difference to declare a direction
        if max(front, rear, left, right) < CAMERA_OBSTACLE_AREA_THRESHOLD:
            return "stationary"
        if abs(fb_diff) >= abs(lr_diff):
            if fb_diff >= threshold:
                return "moving_forward"
            if fb_diff <= -threshold:
                return "moving_backward"
        else:
            if lr_diff >= threshold:
                return "moving_right_to_left"
            if lr_diff <= -threshold:
                return "moving_left_to_right"
        return "stationary"

    def adjust_angle(self, dsmac, lor) -> bool:
        """Rotate until the most prominent object is horizontally centred in the front camera.

        Uses the front camera (cam_id=0).  Rotates ±5° per iteration up to 10 times.
        *dsmac* is treated as an optional COCO label filter (pass 'None' to match any object).
        *lor* (length of robot in cm) is kept for API compatibility.
        Returns True on success (object centred), False if no target found.
        """
        label = None if dsmac in ('None', None, '') else dsmac
        print(f"in RC/adjust_angle: label_filter={label}, lor={lor}")
        for attempt in range(10):
            det = camera_system.get_best_centered_detection(0, label_filter=label)
            if det is None:
                print(f"in RC/adjust_angle: no detection on attempt {attempt+1}/10")
                sleep(0.3)
                continue
            box = det["box"]  # [y1, x1, y2, x2]
            x_mid = (box[1] + box[3]) / 2.0
            offset = x_mid - 0.5  # negative = object is left of centre
            print(f"in RC/adjust_angle: attempt {attempt+1}/10, x_mid={x_mid:.3f}, offset={offset:.3f}, label={det['label']}")
            if abs(offset) <= CAMERA_ALIGN_CENTER_TOLERANCE:
                print("in RC/adjust_angle: object centred — done.")
                return True
            rotate_deg = -5.0 if offset < 0 else 5.0  # rotate towards the object
            self.rotate(rotate_deg)
            sleep(0.1)
        print("in RC/adjust_angle: failed to centre object after 10 attempts.")
        return False

    def adjust_distance_to_checkpoint(self, dsmac, edtc, d) -> bool:
        """Move forward/backward until the target fills *edtc* fraction of the camera frame.

        Uses front camera (cam_id=0) bounding-box area as a distance proxy.
        *edtc*: target bounding-box area (0.0–1.0).
        *d*:    fine-tune distance offset in cm (positive = extra forward).
        *dsmac*: optional COCO label filter.
        Returns True when within ±0.02 area tolerance, False after 20 iterations.
        """
        label = None if dsmac in ('None', None, '') else dsmac
        target_area = float(edtc)
        tolerance = 0.02
        print(f"in RC/adjust_distance_to_checkpoint: target_area={target_area:.3f}, d={d}, label={label}")
        for attempt in range(20):
            current_area = camera_system.get_obstacle_proximity(0, label_filter=label)
            print(f"  attempt {attempt+1}/20: current_area={current_area:.4f}, target={target_area:.4f}")
            if abs(current_area - target_area) <= tolerance:
                if d != 0:
                    self.move_fw(mc_move_speed=1, mc_move_dist=float(d)) if d > 0 else \
                    self.move_bw(mc_move_speed=1, mc_move_dist=abs(float(d)))
                print("in RC/adjust_distance_to_checkpoint: target distance reached.")
                return True
            if current_area < target_area - tolerance:
                self.move_fw(mc_move_speed=1, mc_move_dist=2)  # step 2 cm closer
            else:
                self.move_bw(mc_move_speed=1, mc_move_dist=2)  # step 2 cm back
            sleep(0.15)
        print("in RC/adjust_distance_to_checkpoint: did not reach target after 20 steps.")
        return False

    def align_to_cp(self, dsmac='None', pdtm=10, pdfc=100, lor=66) -> bool:
        """High-level checkpoint alignment using front camera visual feedback.

        Sequence:
          1. adjust_angle  — rotate until target is horizontally centred
          2. adjust_distance_to_checkpoint — approach until bbox area matches target

        *dsmac*: optional COCO label filter (e.g. 'person', 'bottle').
        *pdtm*: reserved movement-time parameter (kept for API compat, unused).
        *pdfc*: target bbox area × 1000 (e.g. 120 → 0.12 area ≈ "close").
        *lor*:  robot length in cm (passed through to adjust_angle).
        Returns True if both stages succeed.
        """
        label = None if dsmac in ('None', None, '') else dsmac
        target_area = float(pdfc) / 1000.0
        print(f"in RC/align_to_cp: label={label}, target_area={target_area:.3f}, lor={lor}")
        angle_ok = self.adjust_angle(dsmac, lor)
        if not angle_ok:
            print("in RC/align_to_cp: angle adjustment failed — no target visible.")
            return False
        dist_ok = self.adjust_distance_to_checkpoint(dsmac, target_area, 0)
        print(f"in RC/align_to_cp: complete. angle_ok={angle_ok}, dist_ok={dist_ok}")
        return dist_ok

# --- Camera System (Raspberry Pi AI Camera / IMX500) ---

class CameraSystem:
    """Manages 4 Raspberry Pi AI Cameras (IMX500) for 360° object detection.

    Each camera runs on-chip inference via the IMX500 neural accelerator.
    Detections are collected continuously in background daemon threads and
    stored per-camera in a thread-safe structure for Flask endpoint queries.

    Camera layout (facing outward from robot centre):
        0 = front,  1 = right,  2 = rear,  3 = left
    """

    def __init__(self, model_path=CAMERA_MODEL_PATH):
        self._lock = threading.Lock()
        self._running = False
        self._threads = []
        # Per-camera state: picam2 instance, imx500 instance, intrinsics, init status
        self._cameras = {}
        # Latest detection snapshot per camera
        self._detections = {
            cam_id: {
                "position": CAMERA_POSITIONS[cam_id],
                "timestamp": None,
                "detections": [],
            }
            for cam_id in range(CAMERA_COUNT)
        }
        self._init_cameras(model_path)

    def _init_cameras(self, model_path):
        for cam_id in range(CAMERA_COUNT):
            try:
                imx500 = IMX500(model_path, camera_num=cam_id)
                intrinsics = imx500.network_intrinsics or NetworkIntrinsics()
                if not intrinsics.task:
                    intrinsics.task = "object detection"
                picam2 = Picamera2(imx500.camera_num)
                fps = intrinsics.inference_rate if intrinsics.inference_rate else 30
                config = picam2.create_preview_configuration(
                    controls={"FrameRate": fps}, buffer_count=4
                )
                picam2.configure(config)
                self._cameras[cam_id] = {
                    "picam2": picam2,
                    "imx500": imx500,
                    "intrinsics": intrinsics,
                    "ok": True,
                }
                print(f"Camera {cam_id} ({CAMERA_POSITIONS[cam_id]}) initialized.")
            except Exception as e:
                print(f"WARNING: Camera {cam_id} ({CAMERA_POSITIONS[cam_id]}) init failed: {e}")
                self._cameras[cam_id] = {"ok": False}

    def _parse_detections(self, np_outputs, intrinsics, imx500):
        """Parse IMX500 post-processed SSD output tensors into a list of dicts.

        Output layout for *_pp (on-chip post-processed) models:
            np_outputs[0][0]  boxes   [max_det, 4]  (y1, x1, y2, x2) normalised 0-1
            np_outputs[1][0]  scores  [max_det]
            np_outputs[2][0]  classes [max_det]
        """
        results = []
        try:
            boxes   = np_outputs[0][0]
            scores  = np_outputs[1][0]
            classes = np_outputs[2][0]
            labels  = intrinsics.labels if intrinsics.labels else []
            for box, score, cls in zip(boxes, scores, classes):
                if float(score) < DETECTION_THRESHOLD:
                    continue
                label = labels[int(cls)] if labels and int(cls) < len(labels) else str(int(cls))
                results.append({
                    "label": label,
                    "confidence": round(float(score), 4),
                    "box": [round(float(v), 4) for v in box],  # [y1, x1, y2, x2]
                })
        except (IndexError, TypeError) as e:
            print(f"WARNING: Detection parse error: {e}")
        return results

    def _camera_loop(self, cam_id):
        cam = self._cameras[cam_id]
        picam2     = cam["picam2"]
        imx500     = cam["imx500"]
        intrinsics = cam["intrinsics"]
        position   = CAMERA_POSITIONS[cam_id]
        try:
            picam2.start(show_preview=False)
            print(f"Camera {cam_id} ({position}) started.")
            while self._running:
                metadata   = picam2.capture_metadata()
                np_outputs = imx500.get_outputs(metadata, add_batch=True)
                detections = []
                if np_outputs is not None:
                    detections = self._parse_detections(np_outputs, intrinsics, imx500)
                with self._lock:
                    self._detections[cam_id]["timestamp"] = datetime.now().isoformat()
                    self._detections[cam_id]["detections"] = detections
                time.sleep(0.033)   # ~30 FPS cap
        except Exception as e:
            print(f"ERROR in camera {cam_id} ({position}) thread: {e}")
        finally:
            try:
                picam2.stop()
                print(f"Camera {cam_id} ({position}) stopped.")
            except Exception as e:
                print(f"WARNING: Error stopping camera {cam_id}: {e}")

    def start(self):
        if self._running:
            return
        self._running = True
        self._threads = []
        for cam_id, cam in self._cameras.items():
            if not cam.get("ok"):
                continue
            t = threading.Thread(
                target=self._camera_loop, args=(cam_id,), daemon=True, name=f"cam-{cam_id}"
            )
            t.start()
            self._threads.append(t)
        print(f"CameraSystem: {len(self._threads)} camera thread(s) started.")

    def stop(self):
        print("CameraSystem: stopping all cameras...")
        self._running = False
        for t in self._threads:
            t.join(timeout=3.0)
        print("CameraSystem: all camera threads stopped.")

    def get_all_detections(self):
        with self._lock:
            return {
                str(cam_id): dict(data) for cam_id, data in self._detections.items()
            }

    def get_camera_detections(self, cam_id):
        with self._lock:
            return dict(self._detections.get(cam_id, {"error": "invalid camera id"}))

    def get_status(self):
        return {
            str(cam_id): {
                "position": CAMERA_POSITIONS[cam_id],
                "initialized": cam.get("ok", False),
            }
            for cam_id, cam in self._cameras.items()
        }

    def get_obstacle_proximity(self, cam_id: int, label_filter: str = None) -> float:
        """Return the largest bounding-box area (0.0–1.0) seen by *cam_id*.

        A value of 0.0 means no qualifying detections.  A larger value means a
        bigger (closer) object is in view.  Pass *label_filter* (e.g. "person")
        to only consider detections matching that COCO label.
        """
        with self._lock:
            data = self._detections.get(cam_id, {})
            detections = data.get("detections", [])
        max_area = 0.0
        for det in detections:
            if label_filter and label_filter not in ('None', None):
                if det.get("label", "").lower() != label_filter.lower():
                    continue
            box = det.get("box", [0, 0, 0, 0])  # [y1, x1, y2, x2] normalised
            area = max(0.0, (box[2] - box[0]) * (box[3] - box[1]))
            if area > max_area:
                max_area = area
        return max_area

    def is_path_clear(self, cam_id: int,
                      area_threshold: float = CAMERA_OBSTACLE_AREA_THRESHOLD) -> bool:
        """Return True when no obstacle-sized object blocks *cam_id*'s view."""
        return self.get_obstacle_proximity(cam_id) < area_threshold

    def get_best_centered_detection(self, cam_id: int,
                                    label_filter: str = None) -> dict:
        """Return the detection whose horizontal centre is closest to frame centre.

        Used for visual alignment (strafing / rotating to centre a target).
        Returns None when no detections are present.
        """
        with self._lock:
            data = self._detections.get(cam_id, {})
            detections = list(data.get("detections", []))
        best = None
        best_dist = 1.0
        for det in detections:
            if label_filter and label_filter not in ('None', None):
                if det.get("label", "").lower() != label_filter.lower():
                    continue
            box = det.get("box", [0, 0, 0, 0])  # [y1, x1, y2, x2]
            x_mid = (box[1] + box[3]) / 2.0
            dist = abs(x_mid - 0.5)
            if dist < best_dist:
                best_dist = dist
                best = det
        return best


# --- Flask App ---
app = Flask(__name__)
motor_instance = Motor()
camera_system = CameraSystem()
camera_system.start()
exiting = False

@app.route("/exit")
def exit_app_route(): global exiting; exiting=True; motor_instance.graceful_exit(); return "Exit initiated."
@app.teardown_request
def teardown_flask(exc): global exiting; import os; time.sleep(0.5); os._exit(0) if exiting else None

@app.route('/mc_move_fw', methods=['GET'])
def flask_mc_move_fw():
    s=float(request.args.get('speed',1.0)); d=float(request.args.get('dist',10.0))
    print(f"Flask /mc_move_fw: speed={s}, dist={d}"); motor_instance.move_fw(s,d)
    return jsonify({'status':'move_fw done', 's':s,'d':d})
@app.route('/mc_move_bw', methods=['GET'])
def flask_mc_move_bw():
    s=float(request.args.get('speed',1.0)); d=float(request.args.get('dist',10.0))
    print(f"Flask /mc_move_bw: speed={s}, dist={d}"); motor_instance.move_bw(s,d)
    return jsonify({'status':'move_bw done', 's':s,'d':d})
@app.route('/mc_rotate', methods=['GET'])
def flask_mc_rotate():
    a=float(request.args.get('angle',30.0))
    print(f"Flask /mc_rotate: angle={a}"); motor_instance.rotate(a)
    return jsonify({'status':'rotate done', 'a':a})
@app.route('/mc_move_left', methods=['GET'])
def flask_mc_move_left():
    s=float(request.args.get('speed',2.0)); d=float(request.args.get('dist',5.0))
    print(f"Flask /mc_move_left: speed={s}, dist={d}"); motor_instance.move_left(s,d)
    return jsonify({'status':'move_left done', 's':s,'d':d})
@app.route('/mc_move_right', methods=['GET'])
def flask_mc_move_right():
    s=float(request.args.get('speed',2.0)); d=float(request.args.get('dist',5.0))
    print(f"Flask /mc_move_right: speed={s}, dist={d}"); motor_instance.move_right(s,d)
    return jsonify({'status':'move_right done', 's':s,'d':d})
@app.route('/mc_stop', methods=['GET'])
def flask_mc_stop(): print("Flask /mc_stop received."); motor_instance.mstop(); return jsonify({'status':'mstop called'})
@app.route('/mc_align_to_cp', methods=['GET'])
def flask_mc_align_to_cp():
    p1=request.args.get('first'); p2=float(request.args.get('second',0))
    p3=float(request.args.get('third',0)); p4=float(request.args.get('forth',0))
    print(f"Flask /mc_align_to_cp: {p1},{p2},{p3},{p4}"); motor_instance.align_to_cp(p1,p2,p3,p4)
    return jsonify({'MACAddr':p1, 'move_dist':p2, 'dist_to_cp':p3, 'len_robot':p4})
@app.route('/shutdown', methods=['GET'])
def flask_shutdown(): print("Flask /shutdown received, initiating exit."); return exit_app_route()

@app.route('/camera/status', methods=['GET'])
def flask_camera_status():
    """Returns which cameras are initialized and their positions."""
    return jsonify(camera_system.get_status())

@app.route('/camera/detections', methods=['GET'])
def flask_camera_all_detections():
    """Returns latest object detections from all 4 cameras combined."""
    return jsonify(camera_system.get_all_detections())

@app.route('/camera/<int:cam_id>/detections', methods=['GET'])
def flask_camera_single_detections(cam_id):
    """Returns latest object detections for a single camera (0=front,1=right,2=rear,3=left)."""
    if cam_id not in range(CAMERA_COUNT):
        return jsonify({"error": f"Invalid camera id {cam_id}. Valid range: 0-{CAMERA_COUNT-1}."}), 400
    return jsonify(camera_system.get_camera_detections(cam_id))

@app.route('/camera/obstacles', methods=['GET'])
def flask_camera_obstacles():
    """Returns obstacle proximity (0.0–1.0) for each camera direction.

    A value > CAMERA_OBSTACLE_AREA_THRESHOLD (0.04) means the path in that
    direction is considered blocked.  Useful for real-time monitoring.
    """
    return jsonify({
        CAMERA_POSITIONS[cam_id]: {
            "cam_id": cam_id,
            "proximity": round(camera_system.get_obstacle_proximity(cam_id), 4),
            "blocked": not camera_system.is_path_clear(cam_id),
        }
        for cam_id in range(CAMERA_COUNT)
    })

if __name__ == '__main__':
    try:
        print(f"Starting Flask app on {rPi_ip}:8080. Ensure 'sudo pigpiod' is running.")
        app.run(host=rPi_ip, port=8080, debug=False)
    except KeyboardInterrupt: print("\nKeyboardInterrupt.")
    except SystemExit: print("SystemExit.")
    except Exception as e: print(f"CRITICAL Error starting Flask: {e}")
    finally:
        print("Application __main__ finally block: Attempting graceful_exit.")
        if not exiting: motor_instance.graceful_exit()
    print("Application shut down.")
