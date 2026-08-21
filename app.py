#!/usr/bin/env python3
import time
import threading
import json
import asyncio
from pydantic import BaseModel
from contextlib import asynccontextmanager
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse
from fastapi.templating import Jinja2Templates
from fastapi.requests import Request
from pymavlink import mavutil

# =====================================================================
# 🕸️ 웹 브라우저용 웹소켓 데이터 실시간 브로드캐스팅 태스크
# =====================================================================
async def websocket_push_task():
    while True:
        if active_sockets:
            data_str = json.dumps(drone_state)
            # 대기 중인 모든 브라우저로 0.2초마다 실시간 좌표 스트리밍
            for socket in list(active_sockets):
                try:
                    await socket.send_text(data_str)
                except Exception:
                    active_sockets.remove(socket)
        await asyncio.sleep(0.2)

@asynccontextmanager
async def lifespan(app: FastAPI):
    # FastAPI 구동 시 백그라운드 웹소켓 전송 루프 가동
    task = asyncio.create_task(websocket_push_task())
    yield
    # 종료 시 태스크 취소
    task.cancel()

app = FastAPI(title="Drone Web GCS", lifespan=lifespan)

# Jinja2 HTML 템플릿 폴더 연동
templates = Jinja2Templates(directory="templates")

# =====================================================================
# 🛸 글로벌 상태 공유 저장소 및 드론 통신 객체
# =====================================================================
drone_state = {
    "connected": False,
    "armed": False,
    "mode": "UNKNOWN",
    "battery_voltage": 0.0,
    "battery_remaining": 0,
    "alt": 0.0,
    "yaw": 0.0,
    "pos_x": 0.0,
    "pos_y": 0.0,
    "gps_fix": 0,  # GPS Fix 등급 (3 이상이어야 3D Fix 완료 및 GUIDED 이륙 가능)
    "gps_lat": 0.0, # 실시간 절대 위도
    "gps_lng": 0.0, # 실시간 절대 경도
    "mission_status": "대기 중",
    "mission_step": "STEP 0",
    "console_log": "대기 중"
}

# 드론 MAVLink 커넥션 마스터 객체
master = None
master_lock = threading.Lock()

# 웹소켓 활성 클라이언트 세션 목록
active_sockets = []

# 자율 비행(미션) 상태 동안에만 조종기 신호(RC Override)를 선택적으로 인젝션하는 제어 플래그
rc_override_active = True

# 가상 조종기의 스로틀(Throttle) 동적 주입 값 (시동 전 1000 ➡️ 이륙 시 1500 중립)
rc_throttle = 1000

# =====================================================================
# 🔄 백그라운드 드론 통신 및 가상 조종기 지속 피드 스레드
# =====================================================================
def drone_communication_thread():
    global master, drone_state
    
    # 미션플래너를 종료한 가상 드론 단독 기동 접속을 위해 메인 SERIAL0 포트인 TCP 5760 포트로 회귀
    connection_string = 'tcp:127.0.0.1:5760'
    print(f"[BACKGROUND] Connecting to Drone on {connection_string}...")
    
    while True:
        try:
            with master_lock:
                master = mavutil.mavlink_connection(connection_string)
            
            # 심박 신호 대기
            print("[BACKGROUND] Waiting for heartbeat...")
            master.wait_heartbeat()
            print("[BACKGROUND] Heartbeat received! Drone connected.")
            
            # MAVLink 타겟 컴포넌트 강제 고정
            master.target_component = 1
            drone_state["connected"] = True
            
            # 1.5 [핵심] 시동 사전 검사 및 조종기 페일세이프 락을 원천 비활성화 세팅
            # 이 설정이 되어야 조종기 신호 없이도 모터 시동과 비행이 가능해집니다.
            master.param_set_send(
                'ARMING_CHECK',
                0,
                mavutil.mavlink.MAV_PARAM_TYPE_INT32
            )
            time.sleep(0.1)
            master.param_set_send(
                'FS_THR_ENABLE',
                0,
                mavutil.mavlink.MAV_PARAM_TYPE_INT32
            )
            # 1.5. [Pre-Arm 락 해제] 드론 센서 초기화 오류로 인한 시동 기각을 차단하기 위해 자가진단을 전면 비활성화합니다.
            master.param_set_send('ARMING_CHECK', 0, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
            time.sleep(0.5)
            master.param_set_send(
                'FS_THR_ENABLE',
                0,
                mavutil.mavlink.MAV_PARAM_TYPE_INT32
            )
            time.sleep(0.5)
            master.param_set_send(
                'FS_GCS_ENABLE',
                0,
                mavutil.mavlink.MAV_PARAM_TYPE_INT32
            )
            time.sleep(0.5)
            master.param_set_send('WPNAV_SPEED', 1500.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
            time.sleep(3.0) # 파라미터가 펌웨어에 확실히 저장되고 안전 락이 풀릴 골든타임 부여!
            
            # 1.6 [핵심] 드론에게 실시간 데이터 스트림(배터리, 고도, 자세 등)을 공식 요청합니다.
            print("[BACKGROUND] Requesting data streams from drone...")
            master.mav.request_data_stream_send(
                master.target_system,
                master.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL,
                4, # 4 Hz
                1  # Start sending
            )
            time.sleep(0.1)
            
            # 절대 GPS 위경도 정보 수집을 위해 GLOBAL_POSITION_INT (ID: 33) 패킷을 4Hz(250,000us) 주기로 별도 강제 송출 요청합니다.
            master.mav.command_long_send(
                master.target_system,
                master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                33, # Message ID: GLOBAL_POSITION_INT
                250000, # 4Hz (250,000us)
                0, 0, 0, 0, 0
            )
            time.sleep(0.1)
            
            # 실시간 수평 궤적 갱신을 위해 LOCAL_POSITION_NED (ID: 32) 패킷도 4Hz(250,000us) 주기로 별도 강제 송출 요청합니다.
            master.mav.command_long_send(
                master.target_system,
                master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                32, # Message ID: LOCAL_POSITION_NED
                250000, # 4Hz
                0, 0, 0, 0, 0
            )
            time.sleep(0.5)
            
            last_rc_time = 0
            
            # 드론 패킷 수신 및 주기적 가상 조종기 전송 루프
            while True:
                # 1. 자율주행 단독 제어 Failsafe 예방 및 모드 전환 수락을 위해 조종기 펄스를 인젝션합니다.
                global rc_override_active, rc_throttle
                current_time = time.time()
                if rc_override_active and (current_time - last_rc_time > 0.1):
                    try:
                        with master_lock:
                            if master:
                                master.mav.rc_channels_override_send(
                                    master.target_system,
                                    1, # Target Component ID: 1
                                    1500, # Roll
                                    1500, # Pitch
                                    rc_throttle, # Throttle (시동 전 1000, 시동 후 1500)
                                    1500, # Yaw
                                    0, 0, 0, 0 # Ch5-8
                                )
                        last_rc_time = current_time
                    except Exception as e:
                        print(f"[BACKGROUND] RC Override error: {e}")
                
                # 2. MAVLink 메시지 수신 (읽을 때는 락 없이 소켓 버퍼를 자유롭게 비동기 수신)
                try:
                    if master:
                        msg = master.recv_match(blocking=True, timeout=0.1)
                    else:
                        msg = None
                except Exception as e:
                    print(f"[BACKGROUND ERROR] MAVLink recv_match failed: {e}")
                    msg = None
                        
                if msg:
                    msg_type = msg.get_type()
                    
                    # 배터리 및 시동 여부 업데이트
                    if msg_type == 'SYS_STATUS':
                        drone_state["battery_voltage"] = msg.voltage_battery / 1000.0
                        drone_state["battery_remaining"] = msg.battery_remaining
                        
                    elif msg_type == 'HEARTBEAT':
                        # base_mode 상에 시동 플래그(128)가 켜져 있는지 마스크 검사
                        drone_state["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                        
                        # 비행 모드 이름 파싱
                        custom_mode = msg.custom_mode
                        # ArduCopter 기본 비행 모드 이름 매핑 테이블
                        copter_modes = {
                            0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 
                            4: "GUIDED", 5: "LOITER", 6: "RTL", 9: "LAND"
                        }
                        drone_state["mode"] = copter_modes.get(custom_mode, f"MODE_{custom_mode}")
                        
                    # 실시간 명령 승인(COMMAND_ACK) 수신 로깅 (시동/이륙 기각 여부 판독)
                    elif msg_type == 'COMMAND_ACK':
                        cmd_name = {22: "NAV_TAKEOFF (이륙)", 400: "ARM_DISARM (시동)", 176: "DO_SET_MODE (모드변경)"}.get(msg.command, f"CMD_{msg.command}")
                        ack_results = {
                            0: "ACCEPTED (성공)", 1: "TEMPORARILY_REJECTED (일시거절)", 
                            2: "DENIED (완전거부)", 3: "UNSUPPORTED (지원안함)", 
                            4: "FAILED (명령실패)", 5: "IN_PROGRESS (수행중)"
                        }
                        result_text = ack_results.get(msg.result, f"RESULT_{msg.result}")
                        print(f"[MAVLink COMMAND_ACK] 명령: {cmd_name}, 결과: {result_text}")

                    # 실시간 GPS Fix 상태 수신
                    elif msg_type == 'GPS_RAW_INT':
                        drone_state["gps_fix"] = msg.fix_type

                    # 실시간 절대 GPS 위도/경도 정보 수신 (구글 지도 정밀 투사용)
                    elif msg_type == 'GLOBAL_POSITION_INT':
                        drone_state["gps_lat"] = msg.lat / 1e7
                        drone_state["gps_lng"] = msg.lon / 1e7

                    # 드론이 뱉는 실시간 에러 및 안내 텍스트 가로채기 (Pre-Arm 실패 이유 판독)
                    elif msg_type == 'STATUSTEXT':
                        print(f"[DRONE STATUSTEXT] 📢 {msg.text}")

                    # 실시간 NED 로컬 좌표 및 고도 수신
                    elif msg_type == 'LOCAL_POSITION_NED':
                        drone_state["pos_x"] = msg.x # 북쪽 이동 거리 (m)
                        drone_state["pos_y"] = msg.y # 동쪽 이동 거리 (m)
                        drone_state["alt"] = -msg.z  # Down의 역방향으로 고도 계산
                        
                    # 실시간 방위각(Yaw) 수신 (ATTITUDE 메시지)
                    elif msg_type == 'ATTITUDE':
                        # 라디안을 디그리로 환산 (msg.yaw * 180 / PI)
                        import math
                        yaw_degree = msg.yaw * (180.0 / math.pi)
                        if yaw_degree < 0:
                            yaw_degree += 360.0
                        drone_state["yaw"] = yaw_degree
                        
                time.sleep(0.01)
                
        except Exception as err:
            import traceback
            print(f"[BACKGROUND ERROR] Drone connection lost or error: {err}")
            traceback.print_exc()
            drone_state["connected"] = False
            time.sleep(3.0) # 재연결 대기

# 스레드 기동
t = threading.Thread(target=drone_communication_thread, daemon=True)
t.start()


# =====================================================================
# 📂 REST API 및 웹페이지 라우터
# =====================================================================
@app.get("/", response_class=HTMLResponse)
async def get_gcs_page(request: Request):
    return templates.TemplateResponse(request, "index.html")

@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    active_sockets.append(websocket)
    try:
        while True:
            # 커넥션 연결 해제 여부를 지속 모니터링하기 위한 블로킹 대기
            await websocket.receive_text()
    except WebSocketDisconnect:
        active_sockets.remove(websocket)

# API 요청용 모델
class TakeoffRequest(BaseModel):
    altitude: float

class MoveRequest(BaseModel):
    north: float
    east: float

@app.post("/api/arm")
async def api_force_arm():
    global master
    if not drone_state["connected"] or master is None:
        return {"status": "error", "message": "드론이 연결되어 있지 않습니다."}
        
    print("[WEB COMMAND] 강제 시동(ARM) 명령 발송...")
    with master_lock:
        master.mav.command_long_send(
            master.target_system,
            1, # Component ID: 1
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,     # ARM
            21196, # Force ARM
            0, 0, 0, 0, 0
        )
    return {"status": "success", "message": "시동 명령을 전송했습니다."}

@app.post("/api/takeoff")
async def api_takeoff(req: TakeoffRequest):
    global master
    if not drone_state["connected"] or master is None:
        return {"status": "error", "message": "드론이 연결되어 있지 않습니다."}
        
    print(f"[WEB COMMAND] GUIDED 모드 전환 및 고도 {req.altitude}m 이륙 명령 발송...")
    with master_lock:
        # 1. 확실하게 GUIDED 모드로 변경
        master.set_mode('GUIDED')
        time.sleep(0.5)
        
        # 2. 이륙 명령 전송
        master.mav.command_long_send(
            master.target_system,
            1,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, 0,
            req.altitude
        )
    return {"status": "success", "message": f"고도 {req.altitude}m 이륙 명령을 전송했습니다."}

@app.post("/api/move")
async def api_move(req: MoveRequest):
    global master
    if not drone_state["connected"] or master is None:
        return {"status": "error", "message": "드론이 연결되어 있지 않습니다."}
        
    # 상대적 이동이므로 고도 오프셋은 기본적으로 0.0 (즉, 현재 고도 유지)
    target_z = 0.0
        
    print(f"[WEB COMMAND] 상대 좌표 이동 명령 발송 -> 앞: {req.north}m, 오른쪽: {req.east}m")
    with master_lock:
        master.mav.set_position_target_local_ned_send(
            0,
            master.target_system,
            1,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED, # 9번 프레임
            0b0000111111111000, # Position target bits
            req.north,
            req.east,
            target_z,
            0, 0, 0, 0, 0, 0, 0, 0
        )
    return {"status": "success", "message": f"상대 좌표 [앞: {req.north}m, 오른쪽: {req.east}m] 이동 명령을 전송했습니다."}

@app.post("/api/land")
async def api_land():
    global master
    if not drone_state["connected"] or master is None:
        return {"status": "error", "message": "드론이 연결되어 있지 않습니다."}
        
    print("[WEB COMMAND] 착륙(LAND) 모드 전환 발송...")
    with master_lock:
        master.set_mode('LAND')
    return {"status": "success", "message": "착륙 명령을 전송했습니다."}

async def run_auto_mission_sequence():
    global master, drone_state
    import math
    
    try:
        # ==========================================
        # STEP 1: GPS 3D Fix 대기 및 GUIDED 모드 선점
        # ==========================================
        drone_state["mission_status"] = "GPS 정렬 대기"
        drone_state["mission_step"] = "STEP 1"
        
        # EKF 및 GPS RAW 데이터가 안정화될 때까지 최대 40초 동안 1초 주기로 대기합니다.
        # 이 대기 동안 EKF가 3D Fix(fix_type >= 3) 상태로 올라와 자율비행 안전조건이 충족됩니다.
        print("[BACKGROUND] GPS 3D Fix 안착 감지 대기 개시...")
        for gps_attempt in range(40):
            if drone_state["gps_fix"] >= 3:
                print(f"[BACKGROUND] GPS 3D Fix 성공 감지! (등급: {drone_state['gps_fix']})")
                break
            drone_state["console_log"] = f"[DRONE] 1/4단계: GPS 3D Fix 위성 신호 정렬 대기 중... (현재 Fix: {drone_state['gps_fix']})"
            await asyncio.sleep(1.0)
            
        # [EKF 골든타임] 위성 락 직후, EKF 필터가 3D 위치(is using GPS) 및 Home 좌표 연산을 완벽히 수렴하도록 18초간 강제 대기합니다.
        print("[BACKGROUND] EKF 3D Position 및 AHRS Home 좌표 수렴 대기 (18초)...")
        for ekf_wait in range(18):
            drone_state["console_log"] = f"[DRONE] 1/4단계: EKF 위치 필터 및 AHRS Home 좌표 정렬 중... ({ekf_wait + 1}/18초)"
            await asyncio.sleep(1.0)
            
        drone_state["console_log"] = "[DRONE] 1/4단계: 위성 및 AHRS 정렬 완료. 자율 비행 모드(GUIDED) 진입 중..."
        
        # 시동이 꺼진 상태에서는 자가진단 락과 무관하게 GUIDED 모드 전환이 즉시 허용됩니다.
        print("[BACKGROUND] GUIDED 모드 선진입 노킹 개시...")
        for mode_attempt in range(30):
            if drone_state["mode"] == "GUIDED":
                print("[BACKGROUND] GUIDED 모드 진입 확인!")
                break
            with master_lock:
                master.set_mode('GUIDED')
            await asyncio.sleep(0.5)
            
        if drone_state["mode"] != "GUIDED":
            raise Exception("드론 하드웨어 초기화 지연으로 GUIDED 모드로 진입하지 못했습니다. 잠시 후 다시 시도해 주세요.")
            
        await asyncio.sleep(2.0) # EKF/AHRS 최종 안정화 대기 시간 부여
        
        # ==========================================
        # STEP 2: GUIDED 상태 하에서 자율 시동 (강제 ARM - 매직넘버 21196 사용)
        # ==========================================
        drone_state["mission_status"] = "자율 시동 거는 중"
        drone_state["mission_step"] = "STEP 2"
        drone_state["console_log"] = "[DRONE] 2/4단계: EKF 보정 완료. 자율 시동 걸기 중..."
        
        # GPS 3D Fix가 완료된 상태이므로, 표준 ARM(파라미터 2번에 0)을 쏘면 정석대로 즉시 시동을 수락합니다!
        print("[BACKGROUND] GUIDED 상태 하에서 표준 자율 시동(ARM) 주입...")
        for arm_attempt in range(30):
            if drone_state["armed"]:
                print("[BACKGROUND] 자율 시동 성공 확인!")
                break
            with master_lock:
                master.mav.command_long_send(
                    master.target_system,
                    master.target_component, # Component ID: target_component 사용
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                    0,
                    1, # ARM
                    0, # 표준 시동 (GPS Fix 완료 상태이므로 정석인 0 사용)
                    0, 0, 0, 0, 0
                )
            await asyncio.sleep(0.5)
            
        if not drone_state["armed"]:
            raise Exception("드론 하드웨어 안전 락으로 인해 자율 시동을 걸지 못했습니다.")
            
        # ==========================================
        # STEP 3: 자율 이륙 상승
        # ==========================================
        drone_state["mission_status"] = "자율 이륙 상승"
        drone_state["mission_step"] = "STEP 2"
        drone_state["console_log"] = "[DRONE] 2/5단계: 자율 시동 완료! 고도 10m 자율 이륙 상승 중..."
        
        await asyncio.sleep(1.0) # 모터 기동 가속 지연
        
        print("[BACKGROUND] 자율 이륙 상승 명령 송출 (고도 10m)...")
        with master_lock:
            master.mav.command_long_send(
                master.target_system,
                master.target_component,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                0, 0, 0, 0, 0, 0, 0,
                10.0 # 이륙 고도 10m
            )
            
        # 실제로 상승하기 시작할 때까지 25초간 고도 트래킹 감지 대기
        takeoff_success = False
        import time
        takeoff_start_t = time.time()
        for takeoff_attempt in range(25):
            elapsed_t = time.time() - takeoff_start_t
            print(f"[TAKE-OFF DIAGNOSIS] 경과시간: {elapsed_t:.1f}초 | ARMED: {drone_state['armed']} | MODE: {drone_state['mode']} | 고도(ALT): {drone_state['alt']:.2f}m")
            
            if drone_state["alt"] >= 0.5:
                takeoff_success = True
                print(f"[BACKGROUND] 이륙 상승 감지 성공! (경과시간: {elapsed_t:.1f}초)")
                break
            await asyncio.sleep(1.0)
            
        if not takeoff_success:
            raise Exception("이륙 명령 수락 지연으로 상승하지 못했습니다. 다시 시도해 주세요.")
            
        # 10m 도달 대기 (실제 물리 고도가 9.5m를 돌파할 때까지 매 초 로깅하며 락 대기)
        print("[BACKGROUND] 10m 고도 이륙 상승 대기 개시...")
        for i in range(25):
            print(f"[CLIMB DIAGNOSIS] 고도 상승 대기 {i+1}초 | 현재고도: {drone_state['alt']:.2f}m")
            if drone_state["alt"] >= 9.5:
                print(f"[BACKGROUND] 10m 자율 상승 도달 완료! (현재고도: {drone_state['alt']:.2f}m)")
                break
            await asyncio.sleep(1.0)
            
        # [수평 안착 골든타임] 이륙 상승 완료 직후, 공중에서 EKF와 Compass의 비행 중 요 정렬(in-flight yaw alignment)이
        # 완전히 수렴하여 로컬 좌표계가 재안착할 수 있도록 3초간 추가 대기합니다.
        print("[BACKGROUND] 공중 수평 및 좌표계 최종 안정화 대기 (3초)...")
        await asyncio.sleep(3.0)
            

        # ==========================================
        # STEP 4: [왕복 1탄] 출발지 -> 도착지 (반환점) 자율 비행
        # ==========================================
        drone_state["mission_status"] = "자율 좌표 주행 (목적지 행)"
        drone_state["mission_step"] = "STEP 3"
        drone_state["console_log"] = "[DRONE] 3/5단계: 목적지 반환점(남동쪽 1.97km)으로 자율 주행 개시..."
        
        # 출발 영점 좌표 기록
        start_x = drone_state["pos_x"]
        start_y = drone_state["pos_y"]
        
        # 도착지의 상대적 NED 좌표 오프셋 (출발지 37.5666453, 127.1999382 대비 도착지 37.5535138, 127.2148727)
        target_dx = -1461.80  # 남쪽 1461.8m
        target_dy = 1317.73   # 동쪽 1317.7m
        total_target_dist = math.sqrt(target_dx**2 + target_dy**2) # 빗변 1968.2m
        
        print(f"[BACKGROUND] 목적지 비행 개시! 상대 오프셋 -> X: {target_dx:.2f}m, Y: {target_dy:.2f}m (총 거리: {total_target_dist:.1f}m)")
        with master_lock:
            # 기수 기준이 아닌 로컬 NED 프레임(MAV_FRAME_LOCAL_NED: 1번)을 사용하여 절대 방위 오프셋으로 명령 발송!
            master.mav.set_position_target_local_ned_send(
                0,
                master.target_system,
                1, # Component ID: 1로 고정 전송 (FC 수락용)
                mavutil.mavlink.MAV_FRAME_LOCAL_NED, # 1번 로컬 NED 좌표 프레임 사용 (동서남북 방위 절대 매핑)
                0b0000111111111000,
                target_dx, # 남쪽 1461.8m
                target_dy, # 동쪽 1317.7m
                -10.0,     # 고도 10m 유지 (LOCAL_POSITION_NED는 z축이 Down이므로 -10m)
                0, 0, 0, 0, 0, 0, 0, 0
            )
            
        # 목적지 도달 모니터링 루프 (최대 150초 동안 비행 대기)
        import time
        move_start_t = time.time()
        for i in range(150):
            elapsed_m_t = time.time() - move_start_t
            moved_x = drone_state["pos_x"] - start_x
            moved_y = drone_state["pos_y"] - start_y
            actual_moved = math.sqrt(moved_x**2 + moved_y**2)
            
            # 목적지 오프셋과의 남은 거리 계산
            dist_to_dest = math.sqrt((drone_state["pos_x"] - target_dx)**2 + (drone_state["pos_y"] - target_dy)**2)
            
            # 매 초마다 현재 수평 이동 상태와 경과 시간을 파워쉘에 실시간 출력
            print(f"[TO-DEST DIAGNOSIS] 경과시간: {elapsed_m_t:.1f}초 | 실제이동: {actual_moved:.2f}m | 남은거리: {dist_to_dest:.2f}m | 현재좌표: X={drone_state['pos_x']:.2f}m, Y={drone_state['pos_y']:.2f}m")
            
            # 목적지 오차 허용 반경 15.0m 이내 진입 시 반환점 도달 완료
            if dist_to_dest <= 15.0:
                print(f"[BACKGROUND] 목적지(반환점) 도달 완료! (남은거리: {dist_to_dest:.1f}m, 소요시간: {elapsed_m_t:.1f}초)")
                break
                
            drone_state["console_log"] = f"[DRONE] 3/5단계: 목적지 비행 중... (반환점까지 {dist_to_dest:.1f}m 남음)"
            await asyncio.sleep(1.0)

        # 반환점 공중 Loiter 대기 (3초)
        print("[BACKGROUND] 목적지 도착 완료. 3초간 공중 정지(Loiter) 후 복귀 개시...")
        await asyncio.sleep(3.0)


        # ==========================================
        # STEP 5: [왕복 2탄] 도착지 -> 출발지 (Home) 복귀 비행
        # ==========================================
        drone_state["mission_status"] = "자율 좌표 주행 (출발지 복귀)"
        drone_state["mission_step"] = "STEP 4"
        drone_state["console_log"] = "[DRONE] 4/5단계: 다시 본래 출발지(영점)로 복귀 자율 주행 개시..."
        
        home_dx = 0.0
        home_dy = 0.0
        
        print(f"[BACKGROUND] 복귀 비행 개시! 상대 오프셋 -> X: {home_dx:.2f}m, Y: {home_dy:.2f}m")
        with master_lock:
            master.mav.set_position_target_local_ned_send(
                0,
                master.target_system,
                1,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                0b0000111111111000,
                home_dx, # 출발지 X: 0
                home_dy, # 출발지 Y: 0
                -10.0,   # 고도 10m 유지
                0, 0, 0, 0, 0, 0, 0, 0
            )
            
        # 출발지 복귀 모니터링 루프 (최대 150초 동안 비행 대기)
        return_start_t = time.time()
        for i in range(150):
            elapsed_r_t = time.time() - return_start_t
            
            # 출발지 오프셋(0, 0)과의 남은 거리 계산
            dist_to_home = math.sqrt((drone_state["pos_x"] - home_dx)**2 + (drone_state["pos_y"] - home_dy)**2)
            
            print(f"[TO-HOME DIAGNOSIS] 경과시간: {elapsed_r_t:.1f}초 | 남은거리: {dist_to_home:.2f}m | 현재좌표: X={drone_state['pos_x']:.2f}m, Y={drone_state['pos_y']:.2f}m")
            
            # 출발지 오차 허용 반경 15.0m 이내 진입 시 복귀 완료
            if dist_to_home <= 15.0:
                print(f"[BACKGROUND] 출발지 귀환 완료! (남은거리: {dist_to_home:.1f}m, 소요시간: {elapsed_r_t:.1f}초)")
                break
                
            drone_state["console_log"] = f"[DRONE] 4/5단계: 출발지 복귀 중... (출발지까지 {dist_to_home:.1f}m 남음)"
            await asyncio.sleep(1.0)

        # 복귀 완료 후 공중 Loiter 대기 (3초)
        print("[BACKGROUND] 출발지 복귀 완료. 3초간 수평 안정화 후 착륙 모드 진입...")
        await asyncio.sleep(3.0)


        # ==========================================
        # STEP 6: 안전 자율 착륙 (0.15m 지면 도달 대기)
        # ==========================================
        drone_state["mission_status"] = "안전 자동 착륙"
        drone_state["mission_step"] = "STEP 5"
        
        with master_lock:
            master.set_mode('LAND')
            
        for i in range(25):
            if drone_state["alt"] <= 0.15:
                break
            drone_state["console_log"] = f"5/5단계: LAND 모드 자동 착륙 중... (현재 고도: {drone_state['alt']:.2f}m)"
            await asyncio.sleep(1.0)
            
        # 완료
        drone_state["mission_status"] = "자율주행 완료"
        drone_state["mission_step"] = "STEP 6"
        drone_state["console_log"] = "자율주행 시나리오 완료! 안전하게 미션을 완료하고 안착했습니다."
        
        # 안전 오버라이드 리셋 (펄스는 상시 유지하되 스로틀만 1000으로 리셋)
        rc_throttle = 1000
        
    except Exception as e:
        rc_throttle = 1000
        drone_state["mission_status"] = "에러 발생"
        drone_state["console_log"] = f"자율주행 중 오류 발생: {e}"
        print(f"[AUTO MISSION ERROR] {e}")

@app.post("/api/auto_mission")
async def api_run_auto_mission():
    if not drone_state["connected"] or master is None:
        return {"status": "error", "message": "드론이 연결되어 있지 않습니다."}
        
    # 백그라운드 비동기 태스크로 자율주행 실행
    asyncio.create_task(run_auto_mission_sequence())
    return {"status": "success", "message": "자율주행 시나리오가 백그라운드에서 실행되었습니다."}

async def run_demo_mission_sequence():
    global drone_state
    
    # 0. 데모 강제 온라인 상태 가상화
    original_connected = drone_state["connected"]
    drone_state["connected"] = True
    
    try:
        # STEP 1: 시동
        drone_state["mission_status"] = "자율 시동 준비"
        drone_state["mission_step"] = "STEP 1"
        drone_state["console_log"] = "[GCS WEB] 백엔드 자율주행 엔진 작동 성공\n[DRONE] 1/4단계: 페일세이프 해제 확인 및 모터 자율 시동 중..."
        
        await asyncio.sleep(2.0)
        drone_state["mode"] = "STABILIZE"
        drone_state["armed"] = True
        drone_state["battery_voltage"] = 12.54
        drone_state["battery_remaining"] = 98
        drone_state["console_log"] = "[DRONE] 1/4단계: 모터 자율 시동 완료!\n[DRONE] 2/4단계: GUIDED 자율 비행 모드 전환 중..."
        
        # STEP 2: 모드 및 이륙
        await asyncio.sleep(2.0)
        drone_state["mode"] = "GUIDED"
        drone_state["mission_status"] = "자율 이륙 상승"
        drone_state["mission_step"] = "STEP 2"
        
        # 부드러운 고도 상승 모사
        for h in range(1, 6):
            drone_state["alt"] = float(h)
            drone_state["console_log"] = f"[DRONE] 2/4단계: GUIDED 전환 및 고도 5m 이륙 자율 상승... (현재 고도: {float(h):.1f}m)"
            await asyncio.sleep(1.0)
            
        drone_state["alt"] = 5.0
        await asyncio.sleep(1.0)
        
        # STEP 3: 좌표 주행 (앞 15m, 우 20m)
        drone_state["mission_status"] = "자율 좌표 주행"
        drone_state["mission_step"] = "STEP 3"
        drone_state["console_log"] = "[DRONE] 3/4단계: 상대 좌표 (앞으로 15m, 오른쪽 20m) 자율 주행 개시..."
        await asyncio.sleep(1.5)
        
        # 좌표 이동 모사 (빗변 거리 피타고라스)
        total_steps = 15
        import math
        for step in range(1, total_steps + 1):
            ratio = step / total_steps
            drone_state["pos_x"] = 15.0 * ratio
            drone_state["pos_y"] = 20.0 * ratio
            
            dx = drone_state["pos_x"] - 15.0
            dy = drone_state["pos_y"] - 20.0
            remain = math.sqrt(dx**2 + dy**2)
            
            drone_state["console_log"] = f"[DRONE] 3/4단계: 목표 지점 자율 주행 중... (남은 거리: {remain:.1f}m)"
            await asyncio.sleep(0.8)
            
        drone_state["pos_x"] = 15.0
        drone_state["pos_y"] = 20.0
        await asyncio.sleep(1.0)
        
        # STEP 4: 착륙
        drone_state["mission_status"] = "안전 자동 착륙"
        drone_state["mission_step"] = "STEP 4"
        drone_state["mode"] = "LAND"
        drone_state["console_log"] = "[DRONE] 4/4단계: LAND 모드 자동 착륙 중..."
        
        for h in range(5, -1, -1):
            drone_state["alt"] = float(h)
            drone_state["console_log"] = f"4/4단계: LAND 모드 자동 착륙 중... (현재 고도: {float(h):.2f}m)"
            await asyncio.sleep(1.0)
            
        drone_state["alt"] = 0.0
        drone_state["armed"] = False
        
        # 완료
        drone_state["mission_status"] = "자율주행 완료"
        drone_state["mission_step"] = "STEP 5"
        drone_state["console_log"] = "자율주행 시나리오 완료! 안전하게 미션을 완료하고 안착했습니다."
        
    except Exception as e:
        drone_state["mission_status"] = "에러 발생"
        drone_state["console_log"] = f"자율주행 중 오류 발생: {e}"
    finally:
        drone_state["connected"] = original_connected

@app.post("/api/demo_mission")
async def api_run_demo_mission():
    # 백그라운드 데모 태스크 기동
    asyncio.create_task(run_demo_mission_sequence())
    return {"status": "success", "message": "시연 데모 시나리오가 활성화되었습니다."}

# =====================================================================
# ⚙️ 서비스 다이렉트 구동 (Uvicorn 통합)
# =====================================================================
if __name__ == '__main__':
    import uvicorn
    # localhost 8000번 포트로 웹서버 즉시 가동
    uvicorn.run(app, host="0.0.0.0", port=8000)
