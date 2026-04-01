import collections
import math
import time

try:
    collections.MutableMapping
except AttributeError:
    import collections.abc
    collections.MutableMapping = collections.abc.MutableMapping
from dronekit import LocationGlobalRelative, VehicleMode, connect

def print_status(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}")
    
print_status("Connecting to vehicle (SITL)...")

connection_string = 'tcp:127.0.0.1:5762'

try:
    vehicle = connect(connection_string, wait_ready=True)
except Exception as e:
    print_status(f"Failed to connect: {e}")
    exit(1)

print_status("Configuring wind parameters (SIM_WIND_...)")

vehicle.parameters['SIM_WIND_SPD'] = 4.0
vehicle.parameters['SIM_WIND_DIR'] = 30.0
vehicle.parameters['SIM_WIND_TURB'] = 2.0
vehicle.parameters['SIM_WIND_TURB_FREQ'] = 0.2

def get_distance_meters(loc1, loc2):
    dlat = loc2.lat - loc1.lat
    dlong = loc2.lon - loc1.lon
    return math.sqrt((dlat * dlat) + (dlong * dlong)) * 1.113195e5

def get_offset_meters(current, target):
    dlat = target.lat - current.lat
    dlong = target.lon - current.lon
    d_north = dlat * 1.113195e5
    d_east = dlong * 1.113195e5 * math.cos(math.radians(current.lat))
    return d_north, d_east

print_status("Waiting for vehicle to become armable...")

while not vehicle.is_armable:
    time.sleep(1)

print_status("Arming motors in STABILIZE mode...")

vehicle.mode = VehicleMode("STABILIZE")
vehicle.armed = True

while not vehicle.armed:
    time.sleep(1)

print_status("Armed!")

# Coordinates
target_lat_A = 50.450739
target_lon_A = 30.461242
target_lat_B = 50.443326
target_lon_B = 30.448078

# Start holding above current position while climbing
start_loc = vehicle.location.global_relative_frame
target_lat = start_loc.lat
target_lon = start_loc.lon
target_alt = 200.0
state = "TAKEOFF"

print_status(f"Starting in state: {state}")

YAW_MID = 1500
RC_MID = 1500

integral_vN = 0.0
integral_vE = 0.0
integral_vD = 0.0
last_time = time.time()
print_time = last_time

MAX_VEL_XY = 15.0
MAX_VEL_UP = 8.0
MAX_VEL_DOWN = 3.0

try:
    while True:
        current_time = time.time()
        dt = current_time - last_time
        if dt < 0.05: # Run around 20 Hz
            time.sleep(0.01)
            continue
        last_time = current_time
        
        loc = vehicle.location.global_relative_frame
        alt = loc.alt if loc.alt is not None else 0
        
        target_loc_B = LocationGlobalRelative(target_lat_B, target_lon_B, target_alt)
        dist_B = get_distance_meters(loc, target_loc_B)
        
        if state == "TAKEOFF":
            if alt > 195.0:
                print_status("Reached altitude! Transitioning to CRUISE to Point B.")
                state = "CRUISE"
                target_lat = target_lat_B
                target_lon = target_lon_B
        elif state == "CRUISE":
            if dist_B < 5.0:
                print_status("Reached Point B! Transitioning to LAND state.")
                state = "LAND"
        elif state == "LAND":
            target_alt -= 2.5 * dt # Descend at 2.5 m/s
            if target_alt < 0:
                target_alt = 0
            
            # If we are almost touching ground, disarm cleanly
            if alt < 1.0:
                print_status("Landed perfectly at Point B. Disarming motors!")
                vehicle.channels.overrides = {}
                vehicle.armed = False
                break
        # -- Position / Navigation P-controller --
        loc_target = LocationGlobalRelative(target_lat, target_lon, 0)
        target_offset_N, target_offset_E = get_offset_meters(loc, loc_target)
        
        # P-controller: position error -> target velocity
        target_vN = target_offset_N * 0.5
        target_vE = target_offset_E * 0.5
        
        speed_target = math.hypot(target_vN, target_vE)
        if speed_target > MAX_VEL_XY:
            target_vN = (target_vN / speed_target) * MAX_VEL_XY
            target_vE = (target_vE / speed_target) * MAX_VEL_XY
            
        vN, vE, vD = vehicle.velocity
        
        # -- Velocity PI-controller --
        v_error_N = target_vN - vN
        v_error_E = target_vE - vE
        
        integral_vN += v_error_N * dt
        integral_vE += v_error_E * dt
        
        # Anti-windup
        integral_vN = max(min(integral_vN, 20.0), -20.0)
        integral_vE = max(min(integral_vE, 20.0), -20.0)
        
        # PI calculation for North and East tilt
        tilt_N = 30.0 * v_error_N + 15.0 * integral_vN
        tilt_E = 30.0 * v_error_E + 15.0 * integral_vE
        
        # Max tilt angle bounds
        tilt_N = max(min(tilt_N, 300.0), -300.0)
        tilt_E = max(min(tilt_E, 300.0), -300.0)
        
        # Transform North/East tilt to Forward/Right (drone perspective)
        heading_rad = math.radians(vehicle.heading)
        out_Forward = tilt_N * math.cos(heading_rad) + tilt_E * math.sin(heading_rad)
        out_Right = tilt_E * math.cos(heading_rad) - tilt_N * math.sin(heading_rad)
        
        # Pitch: lower RC means forward. Roll: higher RC means right.
        pitch_out = int(RC_MID - out_Forward)
        roll_out = int(RC_MID + out_Right)
        
        pitch_out = max(min(pitch_out, 1800), 1200)
        roll_out = max(min(roll_out, 1800), 1200)
        
        # -- Altitude PI-controller --
        # D-velocity is downward, so moving up means negative velocity.
        target_vD = -0.8 * (target_alt - alt)
        if target_vD < -MAX_VEL_UP:
            target_vD = -MAX_VEL_UP
        if target_vD > MAX_VEL_DOWN:
            target_vD = MAX_VEL_DOWN
            
        v_error_D = target_vD - vD
        integral_vD += v_error_D * dt
        integral_vD = max(min(integral_vD, 30.0), -30.0)
        
        # Base hover throttle ~1500 + compensation
        throttle_out = 1500 - (50.0 * v_error_D + 10.0 * integral_vD)
        throttle_out = int(max(min(throttle_out, 2000), 1000))
        
        # Override RC channels
        vehicle.channels.overrides = {
            '1': roll_out, 
            '2': pitch_out, 
            '3': throttle_out, 
            '4': YAW_MID # Single YAW value the whole time
        }
        
        if current_time - print_time > 2.0:
            print_status(f"[{state}] Alt: {alt:.1f}m | Tgt Alt: {target_alt:.1f}m | Dist to Tgt: {math.hypot(target_offset_N, target_offset_E):.1f}m")
            print_status(f"           RC -> Roll: {roll_out}, Pitch: {pitch_out}, Thr: {throttle_out}, Yaw: {YAW_MID}")
            print_time = current_time
            
except KeyboardInterrupt:
    print_status("Mission aborted by user.")
finally:
    vehicle.channels.overrides = {}
    vehicle.close()
    print_status("Vehicle connection closed.")