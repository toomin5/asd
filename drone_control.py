#!/usr/bin/env python3
import time
import threading
from pymavlink import mavutil

# =====================================================================
# 🛸 [MOCK SERVER] 가상 드론 통신 에뮬레이터 (물리 이동 로직 탑재)
# =====================================================================
def start_virtual_drone(port=14599):
    target_addr = f'udpout:127.0.0.1:{port}'
    drone = mavutil.mavlink_connection(target_addr, source_system=1, source_component=1)
    
    armed = False
    mode_id = 0
    
    # 가상 드론의 실시간 물리 위치 및 속도 변수 (NED 좌표계: North, East, Down)
    curr_x, curr_y, curr_z = 0.0, 0.0, 0.0 # 현재 위치 (m)
    target_x, target_y, target_z = 0.0, 0.0, 0.0 # 목표 위치 (m)
    
    print(f"\n[VIRTUAL DRONE] 가상 드론 에뮬레이터 기동 ({target_addr})")
    
    start_time = int(time.time() * 1000)
    
    while True:
        boot_ms = int(time.time() * 1000) - start_time
        
        # 1. 심박수(Heartbeat) 및 배터리 전송
        base_mode = 81 if armed else 80
        if armed:
            base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            
        drone.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode,
            mode_id,
            mavutil.mavlink.MAV_STATE_ACTIVE if armed else mavutil.mavlink.MAV_STATE_STANDBY
        )
        drone.mav.sys_status_send(
            0, 0, 0, 500, 16200, -1, 100, 0, 0, 0, 0, 0, 0
        )
        
        # 2. [실시간 물리 엔진 시뮬레이션] 현재 위치를 목표 위치로 서서히 이동시킵니다 (초당 2m 속도 모의)
        if armed:
            curr_x += (target_x - curr_x) * 0.15
            curr_y += (target_y - curr_y) * 0.15
            curr_z += (target_z - curr_z) * 0.15
            
        # 3. 드론의 실시간 로컬 위치(LOCAL_POSITION_NED) 통신 패킷 전송
        # NED 좌표계이므로, 하늘 방향 고도는 Down 즉 마이너스(-) 값으로 인코딩됩니다.
        drone.mav.local_position_ned_send(
            boot_ms,
            curr_x,
            curr_y,
            curr_z, # z (Down)
            0.1, 0.1, 0.1 # vx, vy, vz (속도)
        )
        
        # 4. 수신한 제어 명령어 파싱 및 상태 업데이트
        try:
            msg = drone.recv_match(blocking=False)
        except ConnectionResetError:
            msg = None
            
        if msg:
            # 시동(ARM) 명령
            if msg.get_type() == 'COMMAND_LONG' and msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                armed = (msg.param1 == 1)
                action = "ARMED" if armed else "DISARMED"
                print(f"[VIRTUAL DRONE] 수신 명령 -> 모터 {action} 완료!")
                if not armed:
                    curr_x, curr_y, curr_z = 0.0, 0.0, 0.0
                    target_x, target_y, target_z = 0.0, 0.0, 0.0
                
            # 비행 모드 전환 명령 (GUIDED=4)
            elif msg.get_type() == 'COMMAND_LONG' and msg.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                mode_id = int(msg.param2)
                mode_name = "GUIDED" if mode_id == 4 else "LAND" if mode_id == 9 else "UNKNOWN"
                print(f"[VIRTUAL DRONE] 수신 명령 -> 비행 모드 '{mode_name}' 전환 완료!")
                drone.mav.command_ack_send(
                    mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                    mavutil.mavlink.MAV_RESULT_ACCEPTED
                )
                
            # 이륙 명령 (TAKEOFF)
            elif msg.get_type() == 'COMMAND_LONG' and msg.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                alt = msg.param7
                target_z = -alt # NED 좌표계이므로 고도 상승은 - 값
                print(f"[VIRTUAL DRONE] 수신 명령 -> 고도 {alt}m 이륙 개시 (목표 Z: {target_z:.1f}m)")
                
            # 로컬 좌표 이동 명령 수신 (SET_POSITION_TARGET_LOCAL_NED)
            elif msg.get_type() == 'SET_POSITION_TARGET_LOCAL_NED':
                target_x = msg.x
                target_y = msg.y
                target_z = msg.z
                print(f"[VIRTUAL DRONE] 수신 명령 -> 지정 위치로 이동 시작! (목표 North: {target_x}m, East: {target_y}m, Alt: {-target_z}m)")
                
            # 착륙 모드(LAND=9) 전환
            elif msg.get_type() == 'SET_MODE':
                mode_id = msg.custom_mode
                if mode_id == 9:
                    target_x, target_y, target_z = curr_x, curr_y, 0.0 # 고도를 0m(지상)으로 타겟팅
                    print(f"[VIRTUAL DRONE] 수신 명령 -> 비행 모드 'LAND' (지상 착륙 개시)")
                    
        time.sleep(0.1)

# =====================================================================
# 🚀 [CLIENT] 자율주행 제어 플랫폼 코드 (이동 미션 시나리오 탑재)
# =====================================================================
def run_autonomous_control(port=14550):
    # 미션플래너 가상 드론이 보조 통신용으로 추가 개방해두는 
    # SERIAL1 TCP 5762 포트로 다이렉트 다중 접속하여 연동합니다.
    connection_string = 'tcp:127.0.0.1:5762'
    print(f"Connecting to Drone on {connection_string}...")
    
    master = mavutil.mavlink_connection(connection_string)
    
    print("Waiting for heartbeat...")
    master.wait_heartbeat()
    master.target_component = 1
    print(f"Heartbeat received! (System ID: {master.target_system}, Component: {master.target_component})")
    
    # 1.5 [핵심] 단독 실행된 가상 드론의 모든 시동 사전 검사를 실시간 비활성화(0) 시킵니다.
    print("Disabling Arming Checks...")
    master.param_set_send(
        'ARMING_CHECK',
        0,
        mavutil.mavlink.MAV_PARAM_TYPE_INT32
    )
    time.sleep(2.0) # 파라미터가 드론 메모리에 실시간 반영되도록 대기합니다.
    
    # 1. 배터리 상태 1회 모니터링
    msg = master.recv_match(type='SYS_STATUS', blocking=True, timeout=1.0)
    if msg:
        voltage = msg.voltage_battery / 1000.0
        print(f"[MONITOR] Battery Voltage: {voltage:.2f}V, Remaining: {msg.battery_remaining}%")

    # 1.8 [핵심] 조종기 무선 차단(RC Failsafe) 락 우회를 위한 가상 조종기 신호 주입
    print("Injecting Virtual RC controller signals...")
    target_comp = 1
    master.mav.rc_channels_override_send(
        master.target_system,
        target_comp,
        1500, # Roll (중립)
        1500, # Pitch (중립)
        1000, # Throttle (최저값)
        1500, # Yaw (중립)
        0, 0, 0, 0 # Ch5-8 (사용 안 함)
    )
    time.sleep(1.0) # 신호가 드론 뇌에 주입되는 시간 대기

    # 2. 모터 시동 (ARM - 강제 시동 매직넘버 21196 주입)
    print("\n[COMMAND] 모터 시동 명령 전송 (ARM)...")
    master.mav.command_long_send(
        master.target_system,
        target_comp,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 
        1,     # param 1: 1 to ARM
        21196, # param 2: 21196 to Force ARM (모든 안전 락 강제 해제)
        0, 0, 0, 0, 0
    )
    
    print("Waiting for arming...")
    master.motors_armed_wait()
    print("-> Motors ARMED! (시동 완료)")

    # 3. 자율 제어 모드 전환 (GUIDED)
    mode_id = 4
    print(f"\n[COMMAND] 자율주행 모드 전환 명령 전송 (GUIDED)...")
    master.mav.command_long_send(
        master.target_system,
        target_comp,
        mavutil.mavlink.MAV_CMD_DO_SET_MODE,
        0,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_id,
        0, 0, 0, 0, 0
    )
    
    while True:
        ack_msg = master.recv_match(type='COMMAND_ACK', blocking=True, timeout=1.0)
        if ack_msg:
            print(f"-> Mode Change ACK: 수락 완료! ({ack_msg})")
            break
        time.sleep(0.2)

    # 4. 이륙 명령 전송 (TAKEOFF: 고도 5m)
    target_altitude = 5.0
    print(f"\n[COMMAND] 이륙 명령 전송 -> 목표 고도 {target_altitude}m...")
    master.mav.command_long_send(
        master.target_system,
        target_comp,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0, 0, 0, 0, 0, 0, 0,
        target_altitude
    )
    
    # 이륙하는 동안 실시간 고도 변동 모니터링 (3초)
    print("Rising up...")
    for _ in range(6):
        pos_msg = master.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=1.0)
        if pos_msg:
            # NED 좌표계이므로 z에 -를 붙여 플러스 고도로 보여줍니다.
            print(f"   [ALTITUDE MONITOR] 현재 고도: {-pos_msg.z:.2f}m / 목표: {target_altitude}m")
        time.sleep(0.5)

    # 5. [이동 미션] 특정 로컬 NED 좌표로 이동 명령 전송 (북쪽 10m, 동쪽 15m, 고도 5m 유지)
    # x: North, y: East, z: Down (고도 5m는 -5.0)
    move_n, move_e, move_d = 10.0, 15.0, -5.0
    print(f"\n[COMMAND] 이동 명령 전송 -> 북쪽(앞) {move_n}m, 동쪽(오른쪽) {move_e}m 이동...")
    
    master.mav.set_position_target_local_ned_send(
        0, # time_boot_ms (unused)
        master.target_system,
        target_comp,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        0b0000111111111000, # 포지션 제어 비트마스크 (속도/가속도 무시, 위치만 반영)
        move_n, move_e, move_d, # 목표 로컬 X, Y, Z 좌표
        0, 0, 0, # vx, vy, vz (무시됨)
        0, 0, 0, # ax, ay, az (무시됨)
        0, 0     # yaw, yaw_rate (무시됨)
    )
    
    # 이동하는 동안의 실시간 드론 좌표 변동 모니터링 (6초)
    print("Moving to target coordinates...")
    for _ in range(12):
        pos_msg = master.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=1.0)
        if pos_msg:
            print(f"   [POSITION MONITOR] North: {pos_msg.x:.2f}m, East: {pos_msg.y:.2f}m, Alt: {-pos_msg.z:.2f}m")
        time.sleep(0.5)

    # 6. 착륙 명령 전송 (LAND)
    land_mode_id = 9
    print(f"\n[COMMAND] 착륙 명령 전송 (LAND)...")
    master.mav.set_mode_send(
        master.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        land_mode_id
    )
    
    # 착륙 과정 실시간 모니터링 (고도가 0m에 수렴할 때까지)
    print("Landing to the ground...")
    for _ in range(8):
        pos_msg = master.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=1.0)
        if pos_msg:
            print(f"   [ALTITUDE MONITOR] 현재 고도: {-pos_msg.z:.2f}m (하강 중...)")
        time.sleep(0.5)
        
    print("-> Landing completed! Program finished.")

# =====================================================================
# ⚙️ 메인 실행부
# =====================================================================
def main():
    # 백그라운드 가상 에뮬레이터를 구동하지 않고, 미션플래너 가상 드론에 다이렉트 연동합니다.
    run_autonomous_control()

if __name__ == '__main__':
    main()
